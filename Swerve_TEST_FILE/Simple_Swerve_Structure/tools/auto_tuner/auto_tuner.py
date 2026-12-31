"""
自寫 Swerve Auto 實車調參：電腦端指令工具

    搭配機器上的 OpMode「Swerve_Tuner」（TeamCode/.../Swerve/core/tuning/SwerveTuner.java）。
    只用 Python 標準函式庫。電腦要先連上 Control Hub 的 Wi-Fi。

* 平常自己調：用 OpMode「Swerve_Tuner」的網頁 http://192.168.43.1:8099 就好，不用這支程式

這支程式只做四件事：送參數 → 跑一輪 → 印結果 → 記錄理由。
參數要改多少由看數字的人（或 Claude）決定，每次都要用 --reason 寫下為什麼。

主要用法：
    python auto_tuner.py routes                     列出測試路線、需要的空間、調哪個參數時用
    python auto_tuner.py state                      機器目前的狀態與參數
    python auto_tuner.py run line60 --clear --reason "基準"
    python auto_tuner.py run line60 --clear --set maxDecelMps2=1.7 --reason "上次過頭 1.8 cm，減速太急"
    python auto_tuner.py history                    過去每一輪的參數、理由、結果
    python auto_tuner.py stop                       立刻停車

    --clear      ! 確認路線需要的空間已經淨空，而且有人拿著 Driver Station；沒寫就不會跑
    --series     把 40 ms 一筆的資料也印出來（看減速曲線、看有沒有來回晃）
    --reset      先回到 Constants 的值再套用 --set
    --no-return  跑完不要自動開回起點

調的順序（一次只改一個，同一條路線至少跑 2 次再比較）：
    0. 先用網頁「量起動功率」「量 kS、kV」量好，不然最後幾公分推不動，怎麼調都不準
    1. maxAccelMps2          line60   起步打滑、翹頭 → 降
    2. kPTranslation         line24   過頭 → 降；最終誤差 > 1 cm → 升（合理範圍 4 ~ 5）
    3. maxDecelMps2          line60   過頭 > 1 cm、煞車點頭 → 降
       ! kPTranslation 要先調：kP 不對時也會過頭，會誤以為是煞車太急
    4. kPTheta               turn90、line24x180   誤差 > 1.5° → 升；過頭 > 2° 或朝向來回變號 → 降
    5. maxLateralAccelMps2   scurve、zigzag       偏離 > 2 cm → 降
    最後用 jumps 檢查連續大跳變

分區：
    1. 網址、路線、參數名稱
    2. HTTP
    3. 跑一輪（心跳、停車確認）
    4. 印結果
    5. 指令
    6. 進入點
"""

import argparse
import json
import os
import sys
import time
import urllib.error
import urllib.request

# =====================================================================
# 1. 網址、路線、參數名稱
# =====================================================================

DEFAULT_ROBOT = os.environ.get("AUTO_TUNER_ROBOT", "http://192.168.43.1:8099")
OPMODE = "Swerve_Tuner"
JOURNAL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "auto_journal.jsonl")   # 一行一輪

# 參數名稱 → Constants.AutoConstants 裡的名稱（印「要抄哪幾行」用）
PARAMS = {
    "maxAccelMps2": "kMaxAccelerationMetersPerSecondSquared",
    "maxDecelMps2": "kMaxDecelMetersPerSecondSquared",
    "kPTranslation": "kPTranslation",
    "kPTheta": "kPThetaController",
    "maxLateralAccelMps2": "kMaxLateralAccelMps2",
}


def line(x, y, speed=1.2, heading=0, passing=False):
    return {"type": "line", "xIn": x, "yIn": y, "headingDeg": heading, "speedMps": speed, "pass": passing}


# 座標：以開始那一刻的車子為原點，x 往前、y 往左 (in)。space = 從車子中心算起需要淨空的範圍
ROUTES = {
    "line24": {"space": "前方 1.4 m、其他方向 0.5 m", "use": "kPTranslation",
               "route": [line(24, 0)]},
    "line60": {"space": "前方 2.5 m、其他方向 0.5 m", "use": "maxAccelMps2、maxDecelMps2",
               "route": [line(60, 0, speed=1.5)]},
    "turn90": {"space": "四周 0.5 m", "use": "kPTheta",
               "route": [{"type": "turn", "headingDeg": 90}]},
    "line24x180": {"space": "前方 1.4 m、其他方向 0.5 m", "use": "kPTheta（邊走邊轉）",
                   "route": [line(24, 0, heading=180)]},
    "scurve": {"space": "前方 1.4 m、左邊 1.1 m、右邊 0.5 m", "use": "maxLateralAccelMps2",
               "route": [{"type": "curve", "controlsIn": [[36, 0], [0, 24]], "xIn": 36, "yIn": 24,
                          "headingDeg": 0, "speedMps": 1.2}]},
    "zigzag": {"space": "前方 1.7 m、左邊 0.8 m、右邊 0.5 m", "use": "maxLateralAccelMps2（折線不停車）",
               "route": [line(12, 12, passing=True), line(24, 0, passing=True),
                         line(36, 12, passing=True), line(48, 0)]},
    "jumps": {"space": "前方 1.1 m、左邊 1.1 m、右邊和後方 0.5 m", "use": "檢查連續大跳變：前 → 左 → 後 → 右",
              "route": [line(24, 0), line(24, 24), line(0, 24), line(0, 0)]},
}

RESULT_TEXT = {"ARRIVED": "到點", "PASSED": "通過", "END_TIMEOUT": "尾端逾時", "SEGMENT_TIMEOUT": "段逾時",
               "RUNNING": "沒跑完"}


# =====================================================================
# 2. HTTP
# =====================================================================

class RobotError(Exception):
    """機器拒絕、連不到，或停車沒有得到確認"""


def request(robot, path, body=None, timeout=0.4):
    """送一個請求，回傳 JSON；連不到丟 OSError，機器回錯誤丟 RobotError"""
    data = None if body is None else json.dumps(body).encode("utf-8")
    req = urllib.request.Request(robot + path, data=data, headers={"Content-Type": "application/json"},
                                 method="GET" if body is None else "POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        text = e.read().decode("utf-8", "replace")
        try:
            text = json.loads(text)["error"]
        except (ValueError, KeyError):
            pass
        raise RobotError(f"機器回 {e.code}：{text}") from None


def request_retry(robot, path, body=None, limit_sec=4.0):
    """不會讓車子動的請求：失敗就重送，直到 limit_sec"""
    deadline = time.monotonic() + limit_sec
    while True:
        try:
            return request(robot, path, body, timeout=1.0)
        except OSError as e:
            if time.monotonic() > deadline:
                raise RobotError(f"連不到機器 {robot}：{e}（有連上 Control Hub Wi-Fi、OpMode 有在跑嗎？）") from None
            time.sleep(0.1)


# =====================================================================
# 3. 跑一輪（心跳、停車確認）
# =====================================================================

def check_ready(robot):
    """開始前檢查：是不是對的 OpMode、有沒有按 START、Pinpoint 好了沒"""
    state = request_retry(robot, "/api/state")
    if state.get("opmode") != OPMODE:
        raise RobotError(f"現在跑的是 {state.get('opmode', '別的 OpMode')}，請在 Driver Station 改選 {OPMODE}")
    if not state["started"]:
        raise RobotError("還沒按 START（Driver Station）")
    if state["mode"] != "IDLE":
        raise RobotError("機器還在跑別的測試，等它跑完或先送 stop")
    if state["pinpoint"] != "READY":
        raise RobotError(f"Pinpoint 還沒準備好（{state['pinpoint']}）")
    return state


def stop_and_confirm(robot, limit_sec=6.0):
    """一直送 stop，直到機器說它是 IDLE；超過 limit_sec 還沒確認就回傳 False"""
    deadline = time.monotonic() + limit_sec
    while time.monotonic() < deadline:
        try:
            request(robot, "/api/stop", {})
            time.sleep(0.12)   # 狀態 50 ms 更新一次
            if request(robot, "/api/state")["mode"] == "IDLE":
                return True
        except (OSError, RobotError):
            time.sleep(0.1)
    return False


def run_once(robot, body):
    """開始 → 每 0.1 s 問一次進度（這就是心跳）→ 拿結果。不管怎麼離開，都會送 stop 並確認停車"""
    result, problem = None, None
    try:
        started = request(robot, "/api/run", body, timeout=1.5)
        run_id = started["id"]
        deadline = time.monotonic() + started["maxSec"] + 3.0
        last_ok = time.monotonic()
        while True:
            time.sleep(0.1)
            try:
                if request(robot, f"/api/status?id={run_id}")["done"]:
                    break
                last_ok = time.monotonic()
            except OSError:
                pass   # 掉一兩個封包沒關係；機器 1.5 s 沒收到就會自己停車
            if time.monotonic() - last_ok > 3.0:
                raise RobotError("連線中斷 3 秒，放棄這一輪")
            if time.monotonic() > deadline:
                raise RobotError("超過時間上限，放棄這一輪")
        result = request_retry(robot, f"/api/result?id={run_id}")
    except KeyboardInterrupt:
        problem = "使用者按了 Ctrl+C"
    except (OSError, RobotError) as e:
        problem = str(e)
    finally:
        if not stop_and_confirm(robot):
            print("! 沒辦法確認機器已經停車：請立刻按 Driver Station 的 STOP", file=sys.stderr)
    return result, problem


# =====================================================================
# 4. 印結果
# =====================================================================

def width(text):
    """中文字在終端機佔兩格"""
    return sum(2 if ord(c) > 0x2E80 else 1 for c in text)


def row(cells, widths):
    return "  ".join(" " * max(0, w - width(c)) + c for c, w in zip(cells, widths))


def print_result(result, constants, series, robot):
    print("參數：" + "  ".join(f"{k}={v:g}" for k, v in result["gains"].items()))
    if result["fault"]:
        print(f"! 中途停止：{result['fault']}")

    # 過頭 = 沿行進方向超過終點；偏離 = 離路徑最遠；加速、減速 = 40 ms 平均的最大值；迴圈 = 平均 / 最慢
    names = ["結果", "時間s", "誤差cm", "誤差°", "過頭cm", "過頭°", "偏離cm", "極速", "加速", "減速", "迴圈ms"]
    widths = [8, 6, 6, 6, 6, 6, 6, 5, 5, 5, 8]
    print(row(names, widths) + "  段")
    for s in result["segments"]:
        cells = [RESULT_TEXT.get(s["result"], s["result"]), f"{s['timeSec']:.2f}", f"{s['finalCm']:.1f}",
                 f"{s['finalDeg']:+.1f}", f"{s['overshootCm']:.1f}", f"{s['overshootDeg']:.1f}",
                 f"{s['maxLateralCm']:.1f}", f"{s['maxSpeedMps']:.2f}", f"{s['maxAccelMps2']:.1f}",
                 f"{s['maxDecelMps2']:.1f}", f"{s['avgLoopMs']:.0f}/{s['maxLoopMs']:.0f}"]
        print(row(cells, widths) + "  " + ("（開回起點）" if s["isReturn"] else s["label"]))

    if series:
        print("\n時間s  段  計畫m/s  實測m/s  偏離cm  朝向差°  離終點cm  對準程度")
        for t, seg, planned, actual, lateral, heading, to_end, scale in result["rows"]:
            print(f"{t:5.2f}  {seg:2.0f}  {planned:7.2f}  {actual:7.2f}  {lateral:6.2f}  {heading:7.2f}"
                  f"  {to_end:8.1f}  {scale:8.2f}")

    changed = [k for k in PARAMS if abs(result["gains"].get(k, constants[k]) - constants[k]) > 1e-6]
    if changed:
        print(f"\n跟 Constants 不一樣的參數（決定採用時，手動填進 robot/{robot}_Constants.java 的 auto. 那幾行再重新安裝）：")
        for k in changed:
            print(f"    {PARAMS[k]} = {result['gains'][k]:g};   // 現在是 {constants[k]:g}")


# =====================================================================
# 5. 指令
# =====================================================================

def cmd_routes(args):
    for name, r in ROUTES.items():
        print(f"{name:<11} 需要空間：{r['space']}\n{'':<11} 用途：{r['use']}")


def cmd_state(args):
    print(json.dumps(request_retry(args.robot, "/api/state"), ensure_ascii=False, indent=2))


def cmd_stop(args):
    if not stop_and_confirm(args.robot):
        raise RobotError("沒辦法確認機器已經停車：請按 Driver Station 的 STOP")
    print("已停車")


def cmd_run(args):
    # 5-1 參數
    gains = {}
    for item in args.set:
        key, _, value = item.partition("=")
        if key not in PARAMS:
            raise RobotError(f"沒有參數 {key!r}，只能改：{'、'.join(PARAMS)}")
        gains[key] = float(value)
    if not args.reason.strip():
        raise RobotError("--reason 不能是空的：寫下為什麼這樣改、預期看到什麼")

    # 5-2 安全
    space = ROUTES[args.route]["space"]
    if not args.clear:
        raise RobotError(f"車子會自己跑。{args.route} 需要淨空：{space}\n"
                         "確認淨空、有人拿著 Driver Station 之後，加上 --clear 再執行一次")
    state = check_ready(args.robot)
    constants = state["constants"]["auto"]
    print(f"開始 {args.route}（需要空間：{space}；Ctrl+C 停車）")

    # 5-3 跑、印、記錄
    result, problem = run_once(args.robot, {"route": ROUTES[args.route]["route"], "gains": gains,
                                            "resetGains": args.reset, "returnToStart": not args.no_return,
                                            # 這個指令如果比後來的 STOP 還晚到，機器就不會執行
                                            "stopCount": state.get("stopCount", -1)})
    entry = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "route": args.route, "set": gains,
             "reason": args.reason, "problem": problem}
    if result:
        entry.update({k: result[k] for k in ("gains", "fault", "segments", "columns", "rows")})
    with open(JOURNAL, "a", encoding="utf-8") as f:
        f.write(json.dumps(entry, ensure_ascii=False) + "\n")
    if problem:
        raise RobotError(problem)
    print_result(result, constants, args.series, state.get("robot", "<車名>"))


def cmd_history(args):
    if not os.path.exists(JOURNAL):
        print("還沒有紀錄")
        return
    with open(JOURNAL, encoding="utf-8") as f:
        entries = [json.loads(text) for text in f if text.strip()]
    for number, e in list(enumerate(entries, 1))[-args.last:]:
        print(f"#{number} {e['time']} {e['route']}  改 {e['set'] or '無'}  理由：{e['reason']}")
        if e.get("problem") or e.get("fault"):
            print(f"    ! {e.get('problem') or e.get('fault')}")
        for s in e.get("segments", []):
            if not s["isReturn"]:
                print(f"    {RESULT_TEXT.get(s['result'], s['result'])} {s['timeSec']:.2f}s  誤差 {s['finalCm']:.1f}cm"
                      f" {s['finalDeg']:+.1f}°  過頭 {s['overshootCm']:.1f}cm  偏離 {s['maxLateralCm']:.1f}cm"
                      f"  加速 {s['maxAccelMps2']:.1f}  減速 {s['maxDecelMps2']:.1f}  {s['label']}")


# =====================================================================
# 6. 進入點
# =====================================================================

def main():
    if hasattr(sys.stdout, "reconfigure"):   # Windows 終端機印中文
        sys.stdout.reconfigure(encoding="utf-8")
        sys.stderr.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description="自寫 Swerve Auto 實車調參")
    ap.add_argument("--robot", default=DEFAULT_ROBOT, help="機器網址")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("routes").set_defaults(func=cmd_routes)
    sub.add_parser("state").set_defaults(func=cmd_state)
    sub.add_parser("stop").set_defaults(func=cmd_stop)
    p = sub.add_parser("history")
    p.add_argument("--last", type=int, default=20, help="最近幾輪")
    p.set_defaults(func=cmd_history)
    p = sub.add_parser("run")
    p.add_argument("route", choices=list(ROUTES))
    p.add_argument("--reason", required=True, help="為什麼這樣改、預期看到什麼")
    p.add_argument("--set", action="append", default=[], metavar="參數=數值")
    p.add_argument("--reset", action="store_true", help="先回到 Constants 的值")
    p.add_argument("--clear", action="store_true", help="已確認空間淨空")
    p.add_argument("--series", action="store_true", help="印出 40 ms 一筆的資料")
    p.add_argument("--no-return", action="store_true", help="跑完不開回起點")
    p.set_defaults(func=cmd_run)

    args = ap.parse_args()
    args.robot = args.robot.rstrip("/")
    try:
        args.func(args)
    except RobotError as e:
        sys.exit(f"! {e}")


if __name__ == "__main__":
    main()
