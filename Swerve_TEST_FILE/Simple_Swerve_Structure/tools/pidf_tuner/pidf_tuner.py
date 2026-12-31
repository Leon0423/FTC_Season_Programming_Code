"""
Swerve 調參工具：Claude 一輪一輪親手調（機器端是 OpMode「Swerve_Tuner」）
* 平常自己調：用 OpMode「Swerve_Tuner」的網頁 http://192.168.43.1:8099 就好，不用這支程式

! 這支程式只負責「下指令、量測、算指標、記錄」，不會建議也不會計算任何增益
! 下一組數字由看報告的 Claude 自己決定，並把理由寫在 --reason

=====================================================================
Claude 調參流程
=====================================================================
0. 準備
   - 人：車子放在比賽地墊上（不是架高），周圍淨空，拿著 Driver Station 隨時能按 STOP
         選 Swerve_Tuner → INIT → START；電池充飽
   - 電腦：Wi-Fi 連 Control Hub，外網走有線或手機 USB（Control Hub 的 Wi-Fi 沒有外網）
   - 另開一個視窗跑  python pidf_tuner.py serve  → 儀表板 http://localhost:8765 給人看

1. 量起動功率 → 填 F
   python pidf_tuner.py ramp --reason "量四顆的起動功率"
   python pidf_tuner.py ramp --sweep --reason "看功率多大才到全速"   → 每顆轉到 250°/s 的功率，填進 Constants 2-6 的「半速功率」
   s = 正轉、反轉裡比較小的起動功率。s 在 0.03 ~ 0.08 → F 填 0.09；其他 → 填 s + 0.03
   ! F 一定要比 s 大：填得跟 s 一樣或更小，快到位時會推不動，到位慢很多

2. 基準
   python pidf_tuner.py pid --set "FL:kF=0.09" --set "FR:kF=0.10" ... --reason "填入量到的 F，當基準"

3. 一次只改一個值，改完看「比上輪」那一行
   python pidf_tuner.py pid --set "FL:kP=0.16" --reason "90° 到位 770 ms 偏慢、沒有過衝 → P 0.125→0.16，預期快 100 ms"
   - 同一輪可以四顆各改各的；但同一顆只改一個值，才知道是誰的效果
   - 沒有改的那顆，兩輪的差就是「量測誤差」：改了之後的差比它小，就當作沒有變
   - 每次改 10 ~ 30%；連續兩輪沒有變好就停，用最好的那一輪

4. 判斷表
   看到什麼                                  代表什麼                    改哪個
   ----------------------------------------  --------------------------  ---------------------------------
   大角度慢，過衝小，全力 % 低               推得不夠用力                P 加
   大角度慢，全力 % 已經很高（> 80%）        伺服已經用盡全力            不用改增益，檢查伺服電壓與齒輪
   過衝 > 5°，來回擺 2 次以上                煞車不夠                    D 加；加了還擺就降 P
   過衝不大，但來回擺 3 次以上、小角度也慢   F 太大，在目標兩邊跳        F 降 0.02
   沒有過衝，大角度卻很慢，換向 > 10 次      D 太大，一直提早煞車        D 降
   快到目標時最後幾度用爬的，停下後差 > 2°   起步推不動                  F 加 0.02（最多比一開始填的多 0.05）
   四顆增益一樣，只有一顆明顯慢              機構或起動功率不同          先跑 ramp 比較，再檢查那顆的齒輪、伺服
   測試直接中止說「卡住」                    推了不轉                    先修機構，不要加增益
   （換向 = 功率變號次數，編碼器雜訊大時本來就會多幾次：看前後輪的差，不要只看絕對值）

5. 換地方重驗：如果前面是架高調的，放到地墊上重跑 ramp 與 pid（輪胎摩擦會讓 F 變大）

6. 整台車的測試（車會跑！前後各留 3 m，先確認四周淨空）
   python pidf_tuner.py drive --power 0.4 --reason "..."  量「功率 → 車速」；--power 負的會倒車，可以來回交替
     跑 0.15、0.3、0.5、0.7 幾種功率，表格最下面會列出量到的 kS / kV / 極速
     --then 0.2 看收油到低功率時的減速：跟 --then 0（煞車）比，就知道是滑行還是煞車
   python pidf_tuner.py heading --reason "..."            鎖車頭；--kp 改 kHeadingHoldP
     * 先做完 drive、把 kS 填進 kDriveKsPower 再測：kS 是 0 時，小角度的修正功率推不動車
     15° 都不動、停下後差很多 → kS 沒填或太小；轉回來慢 → kP 加；過衝或左右擺 → kP 降

7. 寫回程式
   python pidf_tuner.py verify    列出 robot/<車名>_Constants.java 哪幾行要改成什麼（這支程式不會自己改檔）
   Claude 改那個檔 → 編譯 → 人重新 deploy → 再跑一次 verify，全部「一樣」才算完成
   ! 關掉 OpMode 增益就會回到 Constants；要接著調，先用 --set 把上一輪的值送回去（state 會提醒）

其他：state 看狀態、stop 停止、journal 看紀錄（--show 12 看某一輪的細節與波形）、
      inbox 讀使用者在儀表板的留言（--reply 回覆、--wait 等到有新留言才結束）
沒有機器時：python mock_robot.py --port 8199，指令加 --robot http://127.0.0.1:8199

分區：
    1. 常數
    2. 機器連線（心跳、停車）
    3. 檔案：紀錄、留言
    4. 分析：把原始資料變成指標
    5. 報告：印成表格
    6. 指令：測試（ramp / pid / heading / drive）
    7. 指令：其他（state / stop / journal / verify / inbox）
    8. 儀表板伺服器（serve）
    9. 進入點
"""

import argparse
import json
import os
import re
import signal
import sys
import time
import unicodedata
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

# =====================================================================
# 1. 常數（鎖死，不調）
# =====================================================================

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.environ.get("PIDF_DATA_DIR", HERE)     # 紀錄放哪裡（只有測試這支程式時才需要改）
JOURNAL_PATH = os.path.join(DATA_DIR, "journal.jsonl")
RUNS_DIR = os.path.join(DATA_DIR, "runs")
INBOX_PATH = os.path.join(DATA_DIR, "inbox.json")
CONSTANTS_PATH = os.path.join(HERE, "..", "..", "TeamCode", "src", "main", "java", "org", "firstinspires",
                              "ftc", "teamcode", "robot", "{}_Constants.java")   # {} = 車名

DEFAULT_ROBOT = os.environ.get("PIDF_ROBOT", "http://192.168.43.1:8099")
OPMODE = "Swerve_Tuner"
PODS = ["FL", "FR", "BL", "BR"]
GAINS = ["kP", "kD", "kF"]

# 1-1 固定測試序列：每輪都一樣，前後輪才能比
# * 只測到 90°：行駛時輪子最多只要轉 90°（超過就改成馬達反轉）
# * 最後四步每 0.2 秒就換方向，模擬開車時「還沒轉到位又要轉回去」
PID_STEPS = ([[0, 0.8]] + [[deg, 0.8] for deg in (10, 0, 30, 0, 60, 0, 90, 0)]
             + [[45, 0.2], [-45, 0.2], [45, 0.2], [-45, 0.2], [0, 0.8]])
FAST_START = 9            # PID_STEPS 從第幾步開始是快速反轉
HEADING_EVENTS = ([{"type": "step", "deltaDeg": deg, "holdSec": 1.5} for deg in (15, -15, 45, -45, 90, -90)]
                  + [{"type": "release", "stick": stick, "turnSec": 0.6, "holdSec": 1.8} for stick in (0.6, -0.6)])

# 1-2 判定範圍
SWING_DEG = 1.5           # 到目標另一邊超過這麼多才算「擺過去一次」（比編碼器雜訊大）
ARRIVE_DEG = 4.0          # 進到這個範圍而且不再跑出去 = 到位（差 4° 對推力只少 0.2%；再小會被編碼器雜訊干擾）
HEADING_ARRIVE_DEG = 2.5  # 車頭的到位範圍（heading hold 容許誤差 1.5° 再加一點）
STEADY_ACCEL = 0.3        # 單位 m/s²：直走測試結束時加速度小於這個值，才算「已經等速」
REST_SEC = 0.2            # 每一步最後這段時間的平均誤差 = 停下後差多少

# 1-3 好壞門檻（好, 普通）：超過「普通」就算差。只用來上色和寫「狀況」，不影響任何增益
LIMITS = {
    "arrive10": (180, 300), "arrive30": (220, 340), "arrive60": (280, 420), "arrive90": (350, 500),
    "arriveFast": (350, 500), "overshootDeg": (2.5, 5.0), "restDeg": (1.5, 2.2), "swings": (1.5, 3.0), "flips": (7, 10),
    "headingArrive": (700, 1100), "headingOvershoot": (3.0, 8.0),
}
LIMIT_NAMES = {"arrive10": "10° 慢", "arrive30": "30° 慢", "arrive60": "60° 慢", "arrive90": "90° 慢",
               "arriveFast": "快速反轉後慢", "overshootDeg": "過衝大", "restDeg": "停下後差大", "swings": "來回擺",
               "flips": "一直換向"}

# 1-4 連線
HEARTBEAT_SEC = 0.2         # 測試中多久問一次（機器超過 1.5 ~ 2 秒沒被問就自己停）
HEARTBEAT_TIMEOUT = 0.4     # ! 要短：卡住的連線馬上放棄、開新的，才不會被機器誤判成斷線
STOP_SEC = 4.0              # 這麼久都確認不了已停車，就叫人按 Driver Station 的 STOP
LOST_SEC = 5.0              # 連續這麼久都連不上就放棄這一輪
MIN_DRIVE_VOLTS = 11.5      # 整台車會動的測試，電池低於這個值先換電池


class TunerError(Exception):
    """給人看的錯誤訊息"""


class Lost(Exception):
    """連不上機器"""


# =====================================================================
# 2. 機器連線
# =====================================================================

class Robot:
    def __init__(self, base):
        self.base = base.rstrip("/")

    def call(self, path, body=None, timeout=1.0):
        """GET（body=None）或 POST；機器回的錯誤也照樣回傳 JSON，連不上丟 Lost"""
        data = None if body is None else json.dumps(body).encode("utf-8")
        request = urllib.request.Request(self.base + path, data=data, method="GET" if body is None else "POST",
                                         headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                return json.loads(response.read().decode("utf-8"))
        except urllib.error.HTTPError as e:
            try:
                return json.loads(e.read().decode("utf-8"))
            except (ValueError, OSError):
                return {"ok": False, "error": f"HTTP {e.code}"}
        except (OSError, ValueError) as e:
            raise Lost(str(e))

    def state(self, budget_sec=3.0):
        """讀狀態；剛連上 Wi-Fi 時可能掉一兩個封包，多試幾次"""
        end = time.monotonic() + budget_sec
        while True:
            try:
                return self.call("/api/state")
            except Lost as e:
                if time.monotonic() > end:
                    raise TunerError(f"連不上機器 {self.base}（{e}）\n"
                                     f"  檢查：電腦有連 Control Hub 的 Wi-Fi 嗎？OpMode「{OPMODE}」有在跑嗎？")
                time.sleep(0.2)

    def stop(self):
        """送 STOP，並等到機器真的回到 IDLE；成功回傳 True。連線不好時會一直重送，最多 STOP_SEC 秒"""
        end = time.monotonic() + STOP_SEC
        sent = False
        while time.monotonic() < end:
            try:
                if not sent:
                    self.call("/api/stop", {}, timeout=HEARTBEAT_TIMEOUT)
                    sent = True
                if self.call("/api/state", timeout=HEARTBEAT_TIMEOUT).get("mode") == "IDLE":
                    return True
                time.sleep(0.05)
            except Lost:
                pass   # 馬上再試
        return False

    def run_test(self, path, body):
        """開始測試 → 一直問到跑完 → 取回資料。不管怎麼結束，都會送 STOP 並確認機器停了"""
        started = None
        try:
            started = self.call(path, body, timeout=2.0)
            if not started.get("ok"):
                raise TunerError("機器不接受：" + str(started.get("error")))
            self._wait(started)
            result = self._retry(lambda: self.call(f"/api/result?id={started['id']}", timeout=5.0))
            if not result.get("ok"):
                raise TunerError("拿不到結果：" + str(result.get("error")))
            return result
        except Lost as e:
            raise TunerError(f"測試中斷線（{e}），這一輪不算")
        finally:
            # * 機器明確拒絕時不送 STOP：那是別人正在跑的測試
            # * 沒收到回覆（started 是 None）則一定要送：機器可能已經開始了
            if started is None or started.get("ok"):
                self._stop_for_sure()

    def _stop_for_sure(self):
        """停車；過程中不理會 Ctrl+C，不然連按兩下會停不成"""
        old = signal.signal(signal.SIGINT, signal.SIG_IGN)
        stopped = self.stop()
        signal.signal(signal.SIGINT, old)
        if not stopped:
            print("\n!!! 沒辦法確認機器已停止：請直接按 Driver Station 的 STOP !!!\n", file=sys.stderr)

    def _wait(self, started):
        end = time.monotonic() + started["totalSec"] + LOST_SEC
        last_ok = time.monotonic()
        while time.monotonic() < end:
            try:
                status = self.call(f"/api/status?id={started['id']}", timeout=HEARTBEAT_TIMEOUT)
            except Lost:
                if time.monotonic() - last_ok > LOST_SEC:
                    raise
                continue   # * 馬上重問，不要等
            last_ok = time.monotonic()
            if status.get("session", started["session"]) != started["session"]:
                raise TunerError("機器中途重開 OpMode，這一輪不算（增益也回到 Constants 了）")
            if not status.get("ok"):
                raise TunerError("測試不見了：" + str(status.get("error")))
            if status["done"]:
                return
            time.sleep(HEARTBEAT_SEC)
        raise TunerError("等太久都沒跑完")

    @staticmethod
    def _retry(call):
        for attempt in range(3):
            try:
                return call()
            except Lost:
                if attempt == 2:
                    raise
                time.sleep(0.2)


# =====================================================================
# 3. 檔案：紀錄、留言
# =====================================================================

def write_json(path, data):
    """先寫暫存檔再換名，別的程式不會讀到寫一半的檔"""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = f"{path}.{os.getpid()}.tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False)
    for _ in range(20):
        try:
            return os.replace(tmp, path)
        except PermissionError:   # * Windows：剛好有人在讀這個檔
            time.sleep(0.05)
    raise TunerError("寫不進 " + path)


def read_journal():
    if not os.path.exists(JOURNAL_PATH):
        return []
    with open(JOURNAL_PATH, encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def read_run(entry):
    with open(os.path.join(RUNS_DIR, entry["file"]), encoding="utf-8") as f:
        return json.load(f)


def save_round(entry, result):
    """原始資料存 runs/，摘要加到 journal.jsonl 最後一行"""
    entry["file"] = f"round_{entry['round']:04d}_{entry['kind']}.json"
    write_json(os.path.join(RUNS_DIR, entry["file"]), result)
    with open(JOURNAL_PATH, "a", encoding="utf-8") as f:
        f.write(json.dumps(entry, ensure_ascii=False) + "\n")


def read_inbox():
    try:
        with open(INBOX_PATH, encoding="utf-8") as f:
            return json.load(f)["messages"]
    except (OSError, ValueError, KeyError):
        return []


def print_unread():
    unread = [m for m in read_inbox() if not m["read"]]
    for m in unread:
        print(f"\n使用者留言 #{m['id']}（{m['time']}）：{m['text']}")
    if unread:
        print('  → 用  inbox --reply "..."  回覆（會顯示在儀表板）')


# =====================================================================
# 4. 分析：把原始資料變成指標
# =====================================================================

def wrap_deg(deg):
    return (deg + 180.0) % 360.0 - 180.0


def mean(values):
    values = list(values)
    return sum(values) / len(values) if values else 0.0


def sign_changes(values, dead):
    """正負號改變幾次；絕對值小於 dead 的不算"""
    signs = [1 if v > 0 else -1 for v in values if abs(v) >= dead]
    return sum(1 for a, b in zip(signs, signs[1:]) if a != b)


def step_metrics(times, errors, move_deg, arrive_deg):
    """
    一個步階的指標；times 從 0 開始（秒），errors = 目標 − 實際（deg）
        arriveMs      進到 ±arrive_deg 之後就沒有再跑出去的時間；None = 一直沒到
        overshootDeg  往前進方向超過目標最多幾度
        restDeg       最後 REST_SEC 的平均誤差（絕對值）
    """
    outside = [i for i, e in enumerate(errors) if abs(e) > arrive_deg]
    index = outside[-1] + 1 if outside else 0
    sign = 1.0 if move_deg > 0 else -1.0
    return {
        "arriveMs": round(times[index] * 1000) if index < len(times) else None,
        "overshootDeg": round(max(0.0, max(-e * sign for e in errors)), 2),
        "restDeg": round(abs(mean(e for t, e in zip(times, errors) if t > times[-1] - REST_SEC)), 2),
    }


def analyze_pid(result):
    """每顆 pod：每一步的指標 + 一行摘要"""
    rows, steps = result["rows"], result["params"]["steps"]
    out = {}
    for p, pod in enumerate(PODS):
        details, start, prev = [], 0.0, 0.0
        for k, (target, sec) in enumerate(steps):
            part = [r for r in rows if start <= r[0] < start + sec]
            if len(part) >= 3 and k > 0:
                times = [r[0] - start for r in part]
                errors = [wrap_deg(target - r[2 + p]) for r in part]
                powers = [r[6 + p] for r in part]
                step = step_metrics(times, errors, target - prev, ARRIVE_DEG)
                moving = [abs(w) for t, w in zip(times, powers)
                          if step["arriveMs"] is None or t * 1000 <= step["arriveMs"]]
                step.update(index=k, moveDeg=target - prev, sec=sec, flips=sign_changes(powers, 0.05),
                            swings=sign_changes(errors, SWING_DEG),
                            fullPct=round(100 * mean(w >= 0.98 for w in moving)), endErrorDeg=round(errors[-1], 1))
                details.append(step)
            start += sec
            prev = target
        out[pod] = {"steps": details, **summarize_pod(details)}
    return out


def summarize_pod(details):
    """把每一步整理成幾個數字；沒到位的步，到位時間用「這一步的長度」代替並記在 missed"""
    normal = [s for s in details if s["index"] < FAST_START]
    waits = [s for s in details if s["sec"] > 0.5]        # 有等它停下來的步
    summary = {"missed": sum(1 for s in waits if s["arriveMs"] is None)}
    for size in (10, 30, 60, 90):
        same = [s for s in normal if abs(s["moveDeg"]) == size]
        if same:
            summary[f"arrive{size}"] = round(mean(s["arriveMs"] if s["arriveMs"] is not None else s["sec"] * 1000
                                                  for s in same))
    fast = [s for s in waits if s["index"] >= FAST_START]
    if fast:
        summary["arriveFast"] = fast[-1]["arriveMs"] if fast[-1]["arriveMs"] is not None else round(fast[-1]["sec"] * 1000)
    if waits:
        worst = max(waits, key=lambda s: s["overshootDeg"])
        summary.update(overshootDeg=worst["overshootDeg"], overshootStep=worst["moveDeg"],
                       restDeg=max(s["restDeg"] for s in waits),
                       swings=round(mean(s["swings"] for s in waits), 1), flips=round(mean(s["flips"] for s in waits), 1),
                       fullPct=round(mean(s["fullPct"] for s in normal if abs(s["moveDeg"]) == 90)))
    return summary


def analyze_ramp(result):
    """起動功率（機器量的）+ sweep 時的「功率 → 轉速」曲線（正反轉平均，deg/s）"""
    out = {pod: {"start": result["startPower"][pod]} for pod in PODS}
    if not result["params"].get("sweep") or result["fault"]:   # 沒跑完的曲線不能用
        return out
    rows = result["rows"]
    half = next(i for i, r in enumerate(rows) if r[0] > 1.0 and all(r[6 + p] == 0 for p in range(4)))
    for p, pod in enumerate(PODS):
        curve = []
        for step in range(1, 21):   # 功率 0.05 ~ 1.00，每 0.05 一格
            center, speeds = step * 0.05, []
            for part in (rows[:half], rows[half:]):
                near = [r for r in part if abs(abs(r[6 + p]) - center) <= 0.026]
                travel = sum(wrap_deg(b[2 + p] - a[2 + p]) for a, b in zip(near, near[1:]))
                if len(near) > 5:
                    speeds.append(abs(travel) / (near[-1][0] - near[0][0]))
            if speeds:
                curve.append([round(center, 2), round(mean(speeds))])
        out[pod]["curve"] = curve
    return out


def analyze_heading(result):
    rows, start = result["rows"], result["params"]["settleSec"]
    steps, releases = [], []
    for k, event in enumerate(result["params"]["events"]):
        part = [r for r in rows if int(r[1]) == k]
        turn_sec = event.get("turnSec", 0.0)
        if len(part) < 3:
            break
        if event["type"] == "step":
            metric = step_metrics([r[0] - start for r in part], [r[3] - r[2] for r in part],
                                  event["deltaDeg"], HEADING_ARRIVE_DEG)
            metric.update(moveDeg=event["deltaDeg"], crossings=sign_changes([r[3] - r[2] for r in part], 1.0))
            steps.append(metric)
        else:
            after = [r for r in part if r[0] >= start + turn_sec]
            lock = next((r for r in after if r[4] > 0.5), None)
            item = {"stick": event["stick"], "lockMs": None}
            if lock:
                locked = [r for r in after if r[0] >= lock[0]]
                item.update(lockMs=round((lock[0] - start - turn_sec) * 1000),
                            coastDeg=round(abs(lock[2] - after[0][2]), 1), lockDps=round(abs(lock[6])),
                            driftDeg=round(max(abs(r[3] - r[2]) for r in locked), 1),
                            restDeg=round(abs(mean(r[3] - r[2] for r in locked[-20:])), 2))
            releases.append(item)
        start += turn_sec + event["holdSec"]
    return {"kP": result["headingKP"], "steps": steps, "releases": releases}


def analyze_drive(result):
    """
    第一段（固定功率）：最後 0.2 秒的平均車速、還在加速多少、換算成 12 V 的功率
    第二段（收油）：前 0.2 秒的平均減速度
    """
    p = result["params"]
    push = [r for r in result["rows"] if r[1] == 1]
    then = [r for r in result["rows"] if r[1] == 2]
    if len(push) < 6:
        return {}
    sign = 1 if p["power"] > 0 else -1
    end = [r for r in push if r[0] > push[-1][0] - 0.2]
    before = [r for r in push if push[-1][0] - 0.4 < r[0] <= push[-1][0] - 0.2]
    speed = mean(r[3] for r in end) * sign
    out = {"speedMps": round(speed, 3), "volts": round(mean(r[7] for r in end), 2),
           "stillAccel": round((speed - mean(r[3] for r in before) * sign) / 0.2, 2),
           "distanceM": round(abs(result["rows"][-1][4]), 2),
           "leftCm": round(result["rows"][-1][5] * 100, 1), "turnDeg": round(result["rows"][-1][6], 1)}
    out["power12"] = round(abs(p["power"]) * out["volts"] / 12.0, 3)
    out["to90Ms"] = round((next(r[0] for r in push if r[3] * sign >= 0.9 * speed) - push[0][0]) * 1000)
    # * 第二段的前 40 ms 還在反應（馬達、Pinpoint 延遲），不算
    window = [r for r in then if 0.04 <= r[0] - then[0][0] <= 0.26]
    if len(window) >= 3:
        out["decel"] = round((window[0][3] - window[-1][3]) * sign / (window[-1][0] - window[0][0]), 2)
    return out


def drive_line(entries):
    """
    把好幾次 drive 量到的（車速, 功率）連成一條直線：功率（12 V）= kS + kV × 車速
    * 這是「量測結果」：馬達的特性，不是在找最佳增益。至少要 3 種不同功率才算得準
    """
    points = [(e["metrics"]["speedMps"], e["metrics"]["power12"]) for e in entries
              if e["kind"] == "drive" and e["metrics"] and e["metrics"]["stillAccel"] <= STEADY_ACCEL]
    if len(set(round(p, 1) for _, p in points)) < 3:
        return None
    mv, mp = mean(v for v, _ in points), mean(p for _, p in points)
    kv = sum((v - mv) * (p - mp) for v, p in points) / sum((v - mv) ** 2 for v, _ in points)
    ks = mp - kv * mv
    return {"kS": round(ks, 3), "kV": round(kv, 3), "topMps": round((1 - ks) / kv, 2), "count": len(points),
            "worst": round(max(abs(p - ks - kv * v) for v, p in points), 3)}


# =====================================================================
# 5. 報告：印成表格
# =====================================================================

def text_width(text):
    return sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in text)


def print_table(header, lines):
    """第一欄靠左，其他靠右；中文字算兩格寬，對齊才不會歪"""
    table = [header] + lines
    widths = [max(text_width(str(row[c])) for row in table) for c in range(len(header))]
    for row in table:
        cells = [str(cell) for cell in row]
        first = cells[0] + " " * (widths[0] - text_width(cells[0]))
        print("  " + first + "".join("  " + " " * (w - text_width(c)) + c for c, w in zip(cells[1:], widths[1:])))


def number(value, unit=""):
    return "-" if value is None else f"{value:g}{unit}"


def difference(new, old):
    if new is None or old is None:
        return ""
    return "0" if abs(new - old) < 1e-9 else f"{round(new - old, 2):+g}"


def describe(summary):
    """哪些數字超過門檻（只描述現象，不建議怎麼改）"""
    words = [name for key, name in LIMIT_NAMES.items() if (summary.get(key) or 0) > LIMITS[key][1]]
    if summary.get("missed"):
        words.insert(0, f"{summary['missed']} 步沒到位")
    return "、".join(words) or "正常"


def print_report(entry, previous):
    """印一輪的結果；previous = 上一次同類測試（可以是 None）"""
    print(f"第 {entry['round']} 輪  {entry['kind']}{'（模擬機器）' if entry.get('mock') else ''}  {entry['time']}")
    print(f"  理由：{entry['reason']}")
    if entry["changes"]:
        print("  改了：" + "、".join(entry["changes"]))
    print(f"  電池 {entry['volts'][0]:.1f} V（最低 {entry['volts'][1]:.1f}）   "
          f"迴圈 {entry['loopMs'][0]:g} ms（最慢 {entry['loopMs'][1]:g}）")
    if entry["fault"]:
        print(f"  ! 提早結束：{entry['fault']}")
    print()
    {"pid": print_pid, "ramp": print_ramp, "heading": print_heading, "drive": print_drive}[entry["kind"]](entry, previous)


def print_pid(entry, previous):
    keys = ["arrive10", "arrive30", "arrive60", "arrive90", "arriveFast", "overshootDeg", "restDeg", "swings", "flips", "fullPct"]
    lines = []
    for pod in PODS:
        m, g = entry["metrics"][pod], entry["gains"][pod]
        over = number(m.get("overshootDeg")) + (f"（{m['overshootStep']:+g}°）" if m.get("overshootDeg", 0) > LIMITS["overshootDeg"][0] else "")
        lines.append([pod] + [f"{g[k]:g}" for k in GAINS] + [number(m.get(k)) for k in keys[:5]]
                     + [over] + [number(m.get(k)) for k in keys[6:]] + [describe(m)])
        if previous:
            old, old_gains = previous["metrics"][pod], previous["gains"][pod]
            lines.append(["  比上輪"] + ["" if g[k] == old_gains[k] else difference(g[k], old_gains[k]) for k in GAINS]
                         + [difference(m.get(k), old.get(k)) for k in keys] + [""])
    print(f"  到位時間 ms（進到 ±{ARRIVE_DEG:g}° 不再跑出去）；過衝、停下後差單位 °；來回擺、換向 = 平均每步幾次")
    print_table(["", "P", "D", "F", "10°", "30°", "60°", "90°", "快反後", "過衝", "停下後差", "來回擺", "換向", "全力%", "狀況"], lines)
    if previous:
        print(f"  （比上輪 = 跟第 {previous['round']} 輪比；沒改的那顆的差就是量測誤差）")


def print_ramp(entry, previous):
    metrics = entry["metrics"]
    print("  起動功率（開始轉的那一刻）；- = 沒轉（或還沒量到就停了）")
    print_table(["", "正轉", "反轉", "目前 F"],
                [[pod] + [number(v) for v in metrics[pod]["start"]] + [f"{entry['gains'][pod]['kF']:g}"] for pod in PODS])
    if not metrics["FL"].get("curve"):
        return
    print("\n  功率 → 轉速（deg/s，正反轉平均）")
    curves = {pod: dict((p, v) for p, v in metrics[pod]["curve"]) for pod in PODS}
    powers = sorted(set(p for c in curves.values() for p in c))
    print_table(["功率"] + PODS, [[f"{p:.2f}"] + [number(curves[pod].get(p)) for pod in PODS] for p in powers])
    full = []
    for pod in PODS:
        top = max(curves[pod].values())
        full.append(f"{pod} {next(p for p in powers if curves[pod].get(p, 0) >= 0.95 * top):.2f}（{top} deg/s）")
    print("  到達最高轉速 95% 的功率：" + "   ".join(full))


def print_heading(entry, previous):
    m = entry["metrics"]
    print(f"  heading hold kP = {m['kP']:g}；到位 = 進到 ±{HEADING_ARRIVE_DEG:g}° 不再跑出去")
    old = previous["metrics"]["steps"] if previous else []
    lines = []
    for i, s in enumerate(m["steps"]):
        o = old[i] if i < len(old) else {}
        lines.append([f"目標 {s['moveDeg']:+g}°", number(s["arriveMs"], " ms"), difference(s["arriveMs"], o.get("arriveMs")),
                      number(s["overshootDeg"], "°"), difference(s["overshootDeg"], o.get("overshootDeg")),
                      number(s["restDeg"], "°"), s["crossings"]])
    print_table(["", "到位", "比上輪", "過衝", "比上輪", "停下後差", "左右擺"], lines)
    print("\n  放開旋轉搖桿後")
    print_table(["", "多久鎖住", "滑了", "鎖住時還在轉", "鎖住後最遠差", "停下後差"],
                [[f"搖桿 {r['stick']:+g}", number(r["lockMs"], " ms"), number(r.get("coastDeg"), "°"),
                  number(r.get("lockDps"), " °/s"), number(r.get("driftDeg"), "°"), number(r.get("restDeg"), "°")]
                 for r in m["releases"]])


def print_drive(entry, previous):
    m, p = entry["metrics"], entry["params"]
    if not m:
        print("  資料太少，算不出來")
        return
    print_table(["功率", "換算 12 V", "車速 m/s", "還在加速 m/s²", "到 90% 車速", "距離 m", "偏左 cm", "車頭轉"],
                [[f"{p['power']:+g}", m["power12"], m["speedMps"], m["stillAccel"], f"{m['to90Ms']} ms",
                  m["distanceM"], m["leftCm"], f"{m['turnDeg']}°"]])
    if "decel" in m:
        print(f"  收油到 {p['thenPower']:g} 之後，前 0.2 秒的減速度：{m['decel']} m/s²"
              + ("（這就是煞車）" if p["thenPower"] == 0 else "（跟 --then 0 的煞車比，小很多就是在滑行）"))
    if m["stillAccel"] > STEADY_ACCEL:
        print("  ! 測試結束時還在加速，這個車速不是極速（不放進下面的直線）：--sec 加長再測")
    line = m.get("line")
    if line:
        print(f"\n  到目前 {line['count']} 次等速資料連成的直線（量測值）：功率 = {line['kS']} + {line['kV']} × 車速，"
              f"最大誤差 {line['worst']}")
        print(f"  → 量到的 kS = {line['kS']}（kDriveKsPower 目前是 {constants_values(entry['robot'])['kS'][1][0]:g}）、"
              f"kV = {line['kV']}（kDriveKvPowerPerMps）、12 V 極速 = {line['topMps']} m/s")


def print_waves(entry):
    """90° 與 10° 那兩步的誤差與功率，每 40 ms 一格"""
    result = read_run(entry)
    for k, name in ((7, "0° → 90°"), (1, "0° → 10°")):
        start, sec = sum(s for _, s in PID_STEPS[:k]), PID_STEPS[k][1]
        rows = [r for r in result["rows"] if start <= r[0] < start + sec]
        if not rows:
            continue
        picks = [min(rows, key=lambda r: abs(r[0] - start - i * 0.04)) for i in range(int(sec / 0.04))]
        print(f"\n  {name}，每格 40 ms；上 = 還差幾度，下 = 功率 %")
        for p, pod in enumerate(PODS):
            print(f"  {pod} " + "".join(f"{wrap_deg(PID_STEPS[k][0] - r[2 + p]):5.0f}" for r in picks))
            print("     " + "".join(f"{r[6 + p] * 100:5.0f}" for r in picks))


# =====================================================================
# 6. 指令：測試
# =====================================================================

def check_ready(state, moves_robot, force):
    if state.get("opmode") != OPMODE:
        raise TunerError(f"現在跑的 OpMode 是 {state.get('opmode', '?')}，請在 Driver Station 換成 {OPMODE}")
    if not state["started"]:
        raise TunerError("機器還沒開始：請在 Driver Station 按 START")
    if state["mode"] != "IDLE":
        raise TunerError(f"機器正在 {state['mode']}，等它跑完或先執行 stop")
    if moves_robot and state["voltage"] < MIN_DRIVE_VOLTS and not force:
        raise TunerError(f"電池只有 {state['voltage']:.1f} V，先換電池（硬要測就加 --force）")


def run_round(args, kind, path, body, moves_robot=False, changes=(), state=None):
    """一輪的共同流程：檢查 → 跑 → 分析 → 記錄 → 印報告"""
    if len(args.reason.strip()) < 6:
        raise TunerError("--reason 要寫清楚：看到什麼 → 改什麼 → 預期會怎樣")
    robot = Robot(args.robot)
    state = state or robot.state()
    check_ready(state, moves_robot, args.force)
    # 機器用 stopCount 判斷：這個指令如果比後來的 STOP 還晚到，就不會執行
    result = robot.run_test(path, {**body, "stopCount": state.get("stopCount", -1)})

    rows = result["rows"]
    if not rows:
        raise TunerError(f"機器沒有執行這一輪：{result['fault']}")
    gaps = sorted(b[0] - a[0] for a, b in zip(rows, rows[1:])) or [0.0]
    journal = read_journal()
    analyze = {"pid": analyze_pid, "ramp": analyze_ramp, "heading": analyze_heading, "drive": analyze_drive}[kind]
    entry = {
        "round": journal[-1]["round"] + 1 if journal else 1, "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        "session": result["session"], "mock": bool(state.get("mock")), "robot": state["robot"], "kind": kind, "reason": args.reason.strip(),
        "changes": list(changes), "gains": result["gains"], "headingKP": result["headingKP"],
        "params": {k: v for k, v in result["params"].items() if k not in ("steps", "gains", "events", "stopCount")},
        "volts": [result["voltageStart"], result["voltageMin"], result["voltageEnd"]],
        # drive 每 40 ms 才記一筆，看不出迴圈時間，用機器回報的頻率
        "loopMs": [round(1000 / max(state["loopHz"], 1), 1)] * 2 if kind == "drive" else
                  [round(gaps[len(gaps) // 2] * 1000, 1), round(gaps[-1] * 1000, 1)],
        "fault": result["fault"], "metrics": analyze(result),
    }
    # 兩台車的數字不能混著比；沒記車名的舊紀錄都是 oneShooter
    same_car = lambda e: e["mock"] == entry["mock"] and e.get("robot", "oneShooter") == entry["robot"]
    if kind == "drive" and entry["metrics"]:
        entry["metrics"]["line"] = drive_line([e for e in journal if same_car(e)] + [entry])
    save_round(entry, result)
    same = [e for e in journal if e["kind"] == kind and same_car(e) and not e["fault"]]
    print_report(entry, same[-1] if same else None)
    print_unread()


def parse_set(items, current):
    """把 "FL:kP=0.15,kD=0.006" / "ALL:kF=0.09" 套到機器目前的增益上；回傳 (新增益, 改了什麼)"""
    new = {pod: dict(current[pod]) for pod in PODS}
    names = {"p": "kP", "d": "kD", "f": "kF", "kp": "kP", "kd": "kD", "kf": "kF"}
    for item in items or []:
        pod, _, values = item.partition(":")
        targets = PODS if pod.strip().upper() == "ALL" else [pod.strip().upper()]
        for pair in values.split(","):
            key, _, value = pair.partition("=")
            try:
                for target in targets:
                    new[target][names[key.strip().lower()]] = float(value)
            except (KeyError, ValueError):
                raise TunerError(f'看不懂 --set "{item}"，格式像 "FL:kP=0.15,kD=0.006" 或 "ALL:kF=0.09"')
    changes = [f"{pod} {k} {current[pod][k]:g} → {new[pod][k]:g}"
               for pod in PODS for k in GAINS if new[pod][k] != current[pod][k]]
    return new, changes


def check_big_change(name, old, new, force):
    """改太多倍通常是打錯字；原本是 0 的不檢查"""
    if old > 0 and new > 0 and not force and not 0.5 <= new / old <= 2.0:
        raise TunerError(f"{name} 從 {old:g} 改成 {new:g}，超過 2 倍，是不是打錯？確定要這樣就加 --force")


def cmd_pid(args):
    state = Robot(args.robot).state()
    current = {p["name"]: {k: p[k] for k in GAINS} for p in state.get("pods", [])}
    if not current:
        raise TunerError("機器還在啟動，等一下再試")
    new, changes = parse_set(args.set, current)
    for pod in PODS:
        for k in GAINS:
            check_big_change(f"{pod} {k}", current[pod][k], new[pod][k], args.force)
        count = sum(new[pod][k] != current[pod][k] for k in GAINS)
        if count > 1:
            print(f"（提醒：{pod} 這輪同時改了 {count} 個值，之後分不出是誰的效果）")
    run_round(args, "pid", "/api/trial", {"steps": PID_STEPS, "gains": new}, changes=changes, state=state)


def cmd_ramp(args):
    run_round(args, "ramp", "/api/ramp", {"sweep": args.sweep})


def cmd_heading(args):
    state = Robot(args.robot).state()
    old = state.get("headingKP", 0.0)
    new = old if args.kp is None else args.kp
    check_big_change("heading kP", old, new, args.force)
    run_round(args, "heading", "/api/heading", {"kP": new, "settleSec": 0.6, "events": HEADING_EVENTS},
              moves_robot=True, changes=[] if new == old else [f"heading kP {old:g} → {new:g}"], state=state)


def cmd_drive(args):
    run_round(args, "drive", "/api/drive",
              {"power": args.power, "sec": args.sec, "thenPower": args.then, "thenSec": 0.6}, moves_robot=True)


# =====================================================================
# 7. 指令：其他
# =====================================================================

def set_text(gains):
    """把一組增益寫成可以直接貼的 --set"""
    return " ".join(f'--set "{pod}:' + ",".join(f"{k}={gains[pod][k]:g}" for k in GAINS) + '"' for pod in PODS)


def cmd_state(args):
    s = Robot(args.robot).state()
    print(f"{s.get('opmode', '?')}：{s['mode']}{'' if s.get('started') else '（還沒按 START）'}"
          f"{'   上一次停止：' + s['message'] if s.get('message') else ''}")
    if "pods" not in s:
        return
    print(f"  電池 {s['voltage']:.1f} V   迴圈 {s['loopHz']:.0f} Hz   Pinpoint {s['pinpoint']}   heading kP {s['headingKP']:g}")
    print_table(["", "角度", "P", "D", "F"],
                [[p["name"], f"{p['angleDeg']:.1f}°"] + [f"{p[k]:g}" for k in GAINS] for p in s["pods"]])
    rounds = [e for e in read_journal() if e["kind"] == "pid"]
    now = {p["name"]: {k: p[k] for k in GAINS} for p in s["pods"]}
    if rounds and rounds[-1]["session"] != s["session"] and rounds[-1]["gains"] != now:
        print(f"  ! OpMode 重開過，增益已回到 Constants；要接著第 {rounds[-1]['round']} 輪就加：\n    {set_text(rounds[-1]['gains'])}")
    print_unread()


def cmd_stop(args):
    if not Robot(args.robot).stop():
        raise TunerError("STOP 沒有送到（或機器沒有停下來）：請直接按 Driver Station 的 STOP")
    print("已停止（機器回報 IDLE）")


def cmd_journal(args):
    journal = read_journal()
    if args.show:
        entry = next((e for e in journal if e["round"] == args.show), None)
        if not entry:
            raise TunerError(f"沒有第 {args.show} 輪")
        same = [e for e in journal if e["kind"] == entry["kind"] and e["round"] < entry["round"]
                and e["mock"] == entry["mock"] and not e["fault"]]
        print_report(entry, same[-1] if same else None)
        if entry["kind"] == "pid":
            print_waves(entry)
        return
    if not journal:
        print("還沒有紀錄")
    for e in journal[-args.last:]:
        print(f"#{e['round']} {e['time'][5:16]} {e['kind']}{'（模擬）' if e['mock'] else ''}  {e['reason']}")
        if e["changes"]:
            print("     改了：" + "、".join(e["changes"]))
        if e["fault"]:
            print("     ! 提早結束：" + e["fault"])
        elif e["kind"] == "pid":
            print("     " + "   ".join(f"{pod} 90° {number(m.get('arrive90'))} ms 過衝 {number(m.get('overshootDeg'))}°"
                                       for pod, m in e["metrics"].items()))


def constants_values(robot):
    """讀 <車名>_Constants.java 的轉向增益、heading kP、驅動 kS → {名稱: (行號, [值])}"""
    with open(CONSTANTS_PATH.format(robot), encoding="utf-8") as f:
        text = f.read()
    line_of = lambda position: text.count("\n", 0, position) + 1
    found = {}
    for m in re.finditer(r'new PodConfig\("(\w+)".*?new PidfGains\(([^)]*)\)', text, re.S):
        found[m.group(1)] = (line_of(m.start(2)), [float(x) for x in m.group(2).split(",")])
    for name, constant in (("heading", "kHeadingHoldP"), ("kS", "kDriveKsPower")):
        m = re.search(constant + r"\s*=\s*([\d.]+)", text)
        found[name] = (line_of(m.start()), [float(m.group(1))])
    return found


def cmd_verify(args):
    s = Robot(args.robot).state()
    machine = {p["name"]: [p[k] for k in GAINS] for p in s["pods"]}
    machine["heading"] = [s["headingKP"]]
    different, lines = [], []
    for name, (line, values) in constants_values(s["robot"]).items():
        if name not in machine:
            continue
        same = len(values) == len(machine[name]) and all(abs(a - b) < 1e-4 for a, b in zip(values, machine[name]))
        lines.append([name, f"第 {line} 行", ", ".join(f"{v:g}" for v in values),
                      ", ".join(f"{v:g}" for v in machine[name]), "一樣" if same else "不同"])
        if not same:
            different.append((line, f"new PidfGains({', '.join(f'{v:g}' for v in machine[name])})" if name in PODS
                              else f"kHeadingHoldP = {machine[name][0]:g};"))
    print_table(["", s["robot"], "檔案（P, D, F）", "機器", ""], lines)
    if not different:
        print("  全部一樣：檔案裡的值就是機器正在用的值")
        return
    if s.get("mock"):
        print("\n  ! 這是模擬機器調出來的數字，只能當練習，不要填進參數檔")
    print("\n  要改的地方（! 這支程式不會改檔；原本的 TODO: 註解要保留）：")
    for line, code in different:
        print(f"    第 {line} 行 → {code}")


def cmd_inbox(args):
    while args.wait and not any(not m["read"] for m in read_inbox()):
        time.sleep(2)
    messages = read_inbox()
    unread = [m for m in messages if not m["read"]]
    if not unread:
        print("沒有新留言")
    for m in unread:
        print(f"#{m['id']} {m['time']}（第 {m['round']} 輪時）：{m['text']}")
        if args.reply:
            m.update(read=True, reply=args.reply)
    if unread and args.reply:
        write_json(INBOX_PATH, {"messages": messages})
        print("已回覆")


# =====================================================================
# 8. 儀表板伺服器（只給這台電腦看）
# =====================================================================

class DashboardHandler(BaseHTTPRequestHandler):
    """網頁、紀錄、留言；轉給機器的只有「看狀態」和「停止」，網頁上不能開始測試"""
    robot = None

    def log_message(self, *args):
        pass

    def send(self, status, data, content_type="application/json; charset=utf-8"):
        body = data if isinstance(data, bytes) else json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def forward(self, path, body=None):
        try:
            self.send(200, self.robot.call(path, body, timeout=HEARTBEAT_TIMEOUT))
        except Lost as e:
            self.send(200, {"ok": False, "error": str(e)})   # 網頁看 ok 就知道連不上機器

    def parse_request(self):
        """網址不是 localhost 的一律拒絕（別的網站可以把自己的網域指到這台電腦）"""
        if not super().parse_request():
            return False
        if self.headers.get("Host", "").split(":")[0] in ("localhost", "127.0.0.1"):
            return True
        self.send(403, {"error": "只能從這台電腦開"})
        return False

    def do_GET(self):
        url = urlparse(self.path)
        query = parse_qs(url.query)
        try:
            if url.path == "/":
                with open(os.path.join(HERE, "dashboard.html"), "rb") as f:
                    return self.send(200, f.read(), "text/html; charset=utf-8")
            if url.path == "/robot/state":
                return self.forward("/api/state")
            if url.path == "/api/journal":
                since = int(query.get("since", ["0"])[0])
                return self.send(200, {"rounds": [e for e in read_journal() if e["round"] > since],
                                       "limits": LIMITS, "arriveDeg": ARRIVE_DEG, "steps": PID_STEPS,
                                       "events": HEADING_EVENTS})
            if url.path == "/api/run":
                number_ = int(query["round"][0])
                entry = next((e for e in read_journal() if e["round"] == number_), None)
                return self.send(200, read_run(entry)) if entry else self.send(404, {"error": "沒有這一輪"})
            if url.path == "/api/inbox":
                return self.send(200, {"messages": read_inbox()})
            self.send(404, {"error": "沒有這個網址"})
        except (KeyError, ValueError, OSError) as e:
            self.send(400, {"error": str(e)})

    def do_POST(self):
        # ! 只接受這個儀表板網頁送的：別的網站也能叫瀏覽器送請求到 localhost，不擋的話可以冒充使用者留言
        if self.headers.get("Content-Type") != "application/json":
            return self.send(403, {"error": "只接受儀表板送的請求"})
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(min(length, 20000))
        try:
            if self.path == "/robot/stop":
                return self.forward("/api/stop", {})
            if self.path == "/api/inbox":
                text = str(json.loads(raw)["text"]).strip()[:2000]
                if not text:
                    raise ValueError("留言是空的")
                messages, journal = read_inbox(), read_journal()
                messages.append({"id": max([m["id"] for m in messages], default=0) + 1, "time": time.strftime("%H:%M"),
                                 "text": text, "round": journal[-1]["round"] if journal else 0, "read": False, "reply": ""})
                write_json(INBOX_PATH, {"messages": messages})
                return self.send(200, {"ok": True})
            self.send(404, {"error": "沒有這個網址"})
        except (KeyError, ValueError, TypeError, TunerError) as e:
            self.send(400, {"error": str(e)})


def cmd_serve(args):
    DashboardHandler.robot = Robot(args.robot)
    server = ThreadingHTTPServer(("127.0.0.1", args.port), DashboardHandler)
    print(f"儀表板 http://localhost:{args.port}   機器 {args.robot}   （Ctrl+C 結束）", flush=True)
    server.serve_forever()


# =====================================================================
# 9. 進入點
# =====================================================================

def build_parser():
    parser = argparse.ArgumentParser(description="Swerve 調參：Claude 一輪一輪親手調（流程寫在這個檔案最上面）")
    parser.add_argument("--robot", default=DEFAULT_ROBOT, help="機器網址")
    commands = parser.add_subparsers(dest="command", required=True)

    def add(name, func, text):
        p = commands.add_parser(name, help=text)
        p.set_defaults(func=func)
        p.add_argument("--robot", default=argparse.SUPPRESS, help="機器網址")
        return p

    for name, func, text in (("ramp", cmd_ramp, "量起動功率（填 F）"), ("pid", cmd_pid, "改轉向增益並測一輪"),
                             ("heading", cmd_heading, "測鎖車頭（車會原地轉）"), ("drive", cmd_drive, "直走量車速（車會跑）")):
        p = add(name, func, text)
        p.add_argument("--reason", required=True, help="為什麼這樣做：看到什麼 → 改什麼 → 預期會怎樣")
        p.add_argument("--force", action="store_true", help="略過「改超過 2 倍」與「電池太低」的檢查")
        if name == "ramp":
            p.add_argument("--sweep", action="store_true", help="一路加到全功率，算功率 → 轉速曲線")
        if name == "pid":
            p.add_argument("--set", action="append", help='例如 "FL:kP=0.15,kD=0.006" 或 "ALL:kF=0.09"；不給就只重測')
        if name == "heading":
            p.add_argument("--kp", type=float, help="heading hold 的 kP；不給就只重測")
        if name == "drive":
            p.add_argument("--power", type=float, required=True, help="固定功率 -1 ~ 1（負的 = 倒車）")
            p.add_argument("--sec", type=float, default=1.3, help="固定功率跑幾秒（0.2 ~ 2）；車走滿 2 m 會自己停")
            p.add_argument("--then", type=float, default=0.0, help="之後收油到多少功率（0 = 煞車）")
    add("state", cmd_state, "看機器狀態")
    add("stop", cmd_stop, "停止")
    add("verify", cmd_verify, "比對機器與那台車的參數檔")
    p = add("journal", cmd_journal, "看紀錄")
    p.add_argument("--last", type=int, default=8, help="列最後幾輪")
    p.add_argument("--show", type=int, help="看某一輪的細節與波形")
    p = add("inbox", cmd_inbox, "讀使用者的留言")
    p.add_argument("--reply", help="回覆並標為已讀")
    p.add_argument("--wait", action="store_true", help="等到有新留言才結束")
    p = add("serve", cmd_serve, "開儀表板")
    p.add_argument("--port", type=int, default=8765)
    return parser


def main():
    # * Windows 主控台預設不是 UTF-8，不改會變亂碼
    for stream in (sys.stdout, sys.stderr):
        stream.reconfigure(encoding="utf-8")
    args = build_parser().parse_args()
    try:
        args.func(args)
    except TunerError as e:
        sys.exit(f"! {e}")
    except KeyboardInterrupt:
        sys.exit("已中斷")


if __name__ == "__main__":
    main()
