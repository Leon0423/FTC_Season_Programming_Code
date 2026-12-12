"""
自寫 Swerve Auto 實車即時調參：電腦端指令工具

    搭配機器上的 OpMode「Swerve_Auto_LiveTuner」（TeamCode/.../tuning/AutoLiveTuner.java）。
    只用 Python 標準函式庫。電腦要先連上 Control Hub 的 Wi-Fi。

主要用法：
    python auto_tuner.py state                              目前模式、Pinpoint、位置、調參值
    python auto_tuner.py gains                              顯示調參值
    python auto_tuner.py gains --set kPTranslation=5 --set maxDecelMps2=0.7
    python auto_tuner.py gains --reset                      回到 Constants 預設值
    python auto_tuner.py run line24                         跑內建路徑，等跑完印出每段統計
    python auto_tuner.py run --file my_path.json            跑自訂路徑（格式見 AutoLiveTuner 檔頭）
    python auto_tuner.py stop                               立刻停車
    python auto_tuner.py presets                            列出內建路徑

路徑座標：以「按下 run 那一刻的車子」為原點，dxIn 往前、dyIn 往左、dHeadingDeg 相對起始車頭。
預設跑完會自動開回起點（returnToStart），可以重複同一條測試。

分區：
    1. 預設網址與內建路徑
    2. HTTP
    3. 指令
    4. 進入點
"""

import argparse
import json
import os
import sys
import time
import urllib.error
import urllib.request

# =====================================================================
# 1. 預設網址與內建路徑
# =====================================================================

DEFAULT_ROBOT = os.environ.get("AUTO_TUNER_ROBOT", "http://192.168.43.1:8099")

# 每段：type / dxIn / dyIn / dHeadingDeg / speedMps（曲線多 controlsIn）
PRESETS = {
    "line24": [  # 調 kPTranslation / 減速度：往前 24 in
        {"type": "line", "dxIn": 24, "dyIn": 0, "dHeadingDeg": 0, "speedMps": 0.6},
    ],
    "line48fast": [  # 高速煞車測試：往前 48 in
        {"type": "line", "dxIn": 48, "dyIn": 0, "dHeadingDeg": 0, "speedMps": 1.0},
    ],
    "turn90": [  # 調 kPTheta：原地轉 90°
        {"type": "line", "dxIn": 0, "dyIn": 0, "dHeadingDeg": 90, "speedMps": 0.5},
    ],
    "moveturn": [  # 邊走邊轉：往前 36 in 同時轉 90°
        {"type": "line", "dxIn": 36, "dyIn": 0, "dHeadingDeg": 90, "speedMps": 0.6},
    ],
    "square": [  # 正方形 24 in（車頭不轉）
        {"type": "line", "dxIn": 24, "dyIn": 0, "dHeadingDeg": 0, "speedMps": 0.6},
        {"type": "line", "dxIn": 24, "dyIn": 24, "dHeadingDeg": 0, "speedMps": 0.6},
        {"type": "line", "dxIn": 0, "dyIn": 24, "dHeadingDeg": 0, "speedMps": 0.6},
    ],
    "scurve": [  # 調 kPCrossTrack / 側向加速度：S 形曲線
        {"type": "curve", "controlsIn": [[24, 0], [0, 24]], "dxIn": 24, "dyIn": 24,
         "dHeadingDeg": 0, "speedMps": 0.6},
    ],
}


# =====================================================================
# 2. HTTP
# =====================================================================

def http_json(url, body=None, timeout=3.0):
    """送出請求並回傳 JSON；錯誤時印出機器回的訊息後結束"""
    data = None if body is None else json.dumps(body).encode("utf-8")
    req = urllib.request.Request(url, data=data, method="GET" if body is None else "POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        sys.exit(f"機器回傳 {e.code}：{e.read().decode('utf-8', 'replace')}")
    except urllib.error.URLError as e:
        sys.exit(f"連不到機器 {url}：{e.reason}（有連上 Control Hub Wi-Fi、OpMode 有在跑嗎？）")


# =====================================================================
# 3. 指令
# =====================================================================

def cmd_state(args):
    print(json.dumps(http_json(args.robot + "/api/state"), ensure_ascii=False, indent=2))


def cmd_gains(args):
    # 3-1 改值或重設；沒參數就只顯示
    if args.reset:
        http_json(args.robot + "/api/gains", {"reset": True})
    elif args.set:
        body = {}
        for item in args.set:
            key, _, value = item.partition("=")
            body[key.strip()] = float(value)
        http_json(args.robot + "/api/gains", body)
    time.sleep(0.15)  # 等主迴圈套用
    print(json.dumps(http_json(args.robot + "/api/gains"), indent=2))


def cmd_run(args):
    # 3-2 決定路徑
    if args.file:
        with open(args.file, encoding="utf-8") as f:
            payload = json.load(f)
    elif args.preset in PRESETS:
        payload = {"segments": PRESETS[args.preset]}
    else:
        sys.exit(f"沒有內建路徑 {args.preset!r}，可用：{', '.join(PRESETS)}")
    payload.setdefault("returnToStart", not args.no_return)

    # 3-3 開始並等待結果
    run_id = http_json(args.robot + "/api/run", payload)["runId"]
    print(f"run {run_id} 開始（Ctrl+C 會送 stop）")
    try:
        while True:
            time.sleep(0.25)
            result = http_json(f"{args.robot}/api/run/result?id={run_id}")
            if result.get("done"):
                break
    except KeyboardInterrupt:
        http_json(args.robot + "/api/stop", {})
        sys.exit("已送出 stop")

    # 3-4 印出每段統計
    print(f"\n調參值：{json.dumps(result['gains'])}")
    if result.get("aborted"):
        print(f"! 中止：{result.get('reason')}")
    # 偏離cm：曲線 = 離曲線；直線 = 離起點→終點連線（直線也偏 → 輪向誤差 / 背隙）
    # 漂移cm：只有原地轉的段有值，離起點的最大距離（大 → Pinpoint pod offset 不準）
    # loop ms：平均 / 最長一圈（延遲大時，過衝會跟速度成正比）
    header = (f"{'段':<28}{'結果':<8}{'時間s':>7}{'終點cm':>8}{'終點°':>7}{'過衝cm':>8}{'過衝°':>7}"
              f"{'指令m/s':>9}{'實際m/s':>9}{'上限':>6}{'偏離cm':>8}{'漂移cm':>8}{'loop ms':>12}")
    print(header)
    for s in result["segments"]:
        drift = s.get("maxDriftCm")
        drift_text = "-" if drift is None else f"{drift:.2f}"
        loop_text = f"{s.get('avgLoopMs', 0):.0f}/{s.get('maxLoopMs', 0):.0f}"
        print(f"{s['label'][:27]:<28}{s['result'][:7]:<8}{s['timeSec']:>7.2f}{s['finalDistCm']:>8.2f}"
              f"{s['finalHeadingDeg']:>7.2f}{s['overshootCm']:>8.2f}{s['headingOvershootDeg']:>7.2f}"
              f"{s['maxCmdSpeedMps']:>9.3f}{s['maxActualSpeedMps']:>9.3f}{s['speedLimitMps']:>6.2f}"
              f"{s['maxCrossTrackCm']:>8.2f}{drift_text:>8}{loop_text:>12}")


def cmd_stop(args):
    http_json(args.robot + "/api/stop", {})
    print("已停止")


def cmd_presets(args):
    for name, segments in PRESETS.items():
        print(f"{name:<12}{json.dumps(segments)}")


# =====================================================================
# 4. 進入點
# =====================================================================

def main():
    ap = argparse.ArgumentParser(description="自寫 Swerve Auto 實車即時調參")
    ap.add_argument("--robot", default=DEFAULT_ROBOT, help="機器 API 網址")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("state").set_defaults(func=cmd_state)

    p = sub.add_parser("gains")
    p.add_argument("--set", action="append", help="key=value，可重複")
    p.add_argument("--reset", action="store_true", help="回到 Constants 預設值")
    p.set_defaults(func=cmd_gains)

    p = sub.add_parser("run")
    p.add_argument("preset", nargs="?", default="line24", help="內建路徑名稱")
    p.add_argument("--file", help="自訂路徑 JSON 檔")
    p.add_argument("--no-return", action="store_true", help="跑完不開回起點")
    p.set_defaults(func=cmd_run)

    sub.add_parser("stop").set_defaults(func=cmd_stop)
    sub.add_parser("presets").set_defaults(func=cmd_presets)

    args = ap.parse_args()
    args.robot = args.robot.rstrip("/")
    args.func(args)


if __name__ == "__main__":
    main()
