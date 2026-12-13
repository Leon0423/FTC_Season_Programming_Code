"""
Swerve 轉向 PIDF 即時調參：電腦端入口

    搭配機器上的 OpMode「Swerve_PIDF_LiveTuner」（TeamCode/.../tuning/PidfLiveTuner.java）。
    只用 Python 標準函式庫。

主要用法：
    python pidf_tuner.py serve                 開儀表板 http://localhost:8765，並在背景跑自動調參引擎
    python pidf_tuner.py mock                  模擬機器（沒接機器時測試用，port 8199）

下列指令都透過 serve 的 API（預設 http://127.0.0.1:8765）：
    tuner status | start [--stage pidf|heading] [--fresh] | pause | resume | stop
    config                                     顯示目前設定（儀表板改的值）
    config --set trial.holdSec=1.0 --set tune.params.kI=true
    report --last 25                           最近 N 輪摘要（給 Claude 判斷用）
    wait --round 50 --timeout 540              等到第 50 輪完成、狀態改變，或使用者有新留言
    note --text "評語" [--target heading]      評語寫進最後一筆（儀表板會顯示；預設依目前階段）
    inbox [--peek]                             讀使用者在儀表板「留言給 Claude」的未讀留言（預設讀完標為已讀）
    watch-inbox                                等到有新留言才結束（Claude 放在背景跑，留言會立刻叫醒它）
    seed --pod FL --gains 1.2,0,0.03,0.04      直接指定某顆 pod 的起點
    manual --all 1.2,0,0.03,0.04               暫停時手動測一次

分區：
    1. 路徑與預設網址
    2. 儀表板伺服器（serve）
    3. 指令：tuner / config / note / seed / manual / inbox
    4. 指令：report / wait
    5. 進入點
"""

import argparse
import json
import os
import sys
import time
import urllib.error
import urllib.request
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import tuner_core as core  # noqa: E402

# =====================================================================
# 1. 路徑與預設網址
# =====================================================================

DEFAULT_ROBOT = os.environ.get("PIDF_ROBOT", "http://192.168.43.1:8099")
DEFAULT_SERVER = os.environ.get("PIDF_SERVER", "http://127.0.0.1:8765")
INBOX_PATH = os.path.join(HERE, "inbox.json")   # 使用者留給 Claude 的話（不進版控）


# =====================================================================
# 2. 儀表板伺服器（serve）：靜態檔 + /api/*（調參引擎）+ /robot/*（代理到機器）
# =====================================================================

def cmd_serve(args):
    from autotune import AutoTuner, HISTORY_PATH  # noqa: F401
    import threading
    tuner = AutoTuner(args.robot)
    robot = args.robot.rstrip("/")
    inbox_lock = threading.Lock()
    watcher = {"seen": 0.0}   # Claude 的監看程式最後一次來問的時間（儀表板顯示「Claude 在線」用）

    # 2-0 留言箱：儀表板寫入，Claude 用 inbox / wait 讀取
    def inbox_load():
        return core.read_json(INBOX_PATH, {"messages": []})

    def inbox_add(text):
        text = (text or "").strip()
        if not text:
            raise ValueError("留言是空的")
        with inbox_lock:
            box = inbox_load()
            mid = max((m["id"] for m in box["messages"]), default=0) + 1
            st = tuner.get_status()
            box["messages"].append({"id": mid, "time": time.strftime("%H:%M:%S"), "text": text[:2000],
                                    "round": st.get("round"), "read": False, "reply": ""})
            core.write_json(INBOX_PATH, box)
            return mid

    def inbox_ack(ids, reply):
        with inbox_lock:
            box = inbox_load()
            for m in box["messages"]:
                if ids is None or m["id"] in ids:
                    m["read"] = True
                    if reply:
                        m["reply"] = reply
            core.write_json(INBOX_PATH, box)

    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *a, **kw):
            super().__init__(*a, directory=HERE, **kw)

        def log_message(self, *a):
            pass

        def end_headers(self):
            self.send_header("Cache-Control", "no-store")
            super().end_headers()

        def _json(self, status, obj):
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self):
            n = int(self.headers.get("Content-Length") or 0)
            return json.loads(self.rfile.read(n) or b"{}") if n else {}

        def _proxy(self, method):
            url = robot + self.path[len("/robot"):]
            n = int(self.headers.get("Content-Length") or 0)
            data = self.rfile.read(n) if n else None
            req = urllib.request.Request(url, data=data, method=method, headers={"Content-Type": "application/json"})
            try:
                with urllib.request.urlopen(req, timeout=3.0) as resp:
                    body, status = resp.read(), resp.status
            except urllib.error.HTTPError as e:
                body, status = e.read(), e.code
            except Exception as e:
                body, status = json.dumps({"ok": False, "error": "robot unreachable: " + str(e)}).encode(), 502
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        # 2-1 GET
        def do_GET(self):
            u = urlparse(self.path)
            if u.path.startswith("/robot/"):
                return self._proxy("GET")
            if u.path == "/api/config":
                return self._json(200, tuner.load_config())
            if u.path == "/api/tuner":
                return self._json(200, tuner.get_status())
            if u.path == "/api/history":
                since = int(parse_qs(u.query).get("since", ["0"])[0])
                # ! 引擎會同時改 history，序列化要在鎖裡面做
                with tuner.lock:
                    trials = [t for t in tuner.history.get("trials", []) if t["seq"] > since]
                    # * 評語、接受結果會在之後才寫進較舊的那筆，所以最後 30 筆一律重送
                    tail = tuner.history.get("trials", [])[-30:]
                    meta = tuner.history.get("meta", {})
                    return self._json(200, {"meta": meta, "trials": trials, "recent": tail})
            if u.path == "/api/heading-history":
                with tuner.lock:
                    return self._json(200, {"trials": tuner.heading_history.get("trials", [])})
            if u.path == "/api/inbox":
                if parse_qs(u.query).get("watch"):
                    watcher["seen"] = time.time()
                with inbox_lock:
                    box = inbox_load()
                box["watcherAgeSec"] = (time.time() - watcher["seen"]) if watcher["seen"] else None
                return self._json(200, box)
            if u.path == "/":
                self.path = "/dashboard.html"
            return super().do_GET()

        # 2-2 POST
        def do_POST(self):
            u = urlparse(self.path)
            if u.path.startswith("/robot/"):
                return self._proxy("POST")
            try:
                body = self._body()
                if u.path == "/api/config":
                    return self._json(200, {"ok": True, "config": tuner.save_config(body)})
                if u.path == "/api/tuner":
                    action = body.get("action")
                    if action == "start":
                        tuner.start(stage=body.get("stage") or "pidf", fresh=bool(body.get("fresh")))
                    elif action in ("pause", "resume", "stop"):
                        getattr(tuner, action)()
                    else:
                        raise ValueError("未知動作 " + str(action))
                    return self._json(200, {"ok": True, "status": tuner.get_status()})
                if u.path == "/api/seed":
                    tuner.seed(body["pod"], body["gains"])
                    return self._json(200, {"ok": True})
                if u.path == "/api/manual-trial":
                    tuner.manual_trial(body["gains"], body.get("label") or "手動測試")
                    return self._json(200, {"ok": True})
                if u.path == "/api/note":
                    target, seq = tuner.add_note(body["text"], body.get("seq"), body.get("target") or "auto")
                    return self._json(200, {"ok": True, "target": target, "seq": seq})
                if u.path == "/api/inbox":
                    return self._json(200, {"ok": True, "id": inbox_add(body.get("text"))})
                if u.path == "/api/inbox/ack":
                    inbox_ack(body.get("ids"), body.get("reply") or "")
                    return self._json(200, {"ok": True})
                return self._json(404, {"ok": False, "error": "unknown path"})
            except Exception as e:
                return self._json(400, {"ok": False, "error": str(e)})

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print(f"儀表板：http://localhost:{args.port}   機器：{robot}", flush=True)
    server.serve_forever()


# =====================================================================
# 3. 指令：tuner / config / note / seed / manual
# =====================================================================

def api(args, path, body=None, timeout=5.0):
    try:
        return core.http_json(args.server + path, body, timeout)
    except core.RobotError:
        sys.exit(f"連不上儀表板伺服器 {args.server}，請先執行 pidf_tuner.py serve")


def parse_gains(text):
    parts = [float(x) for x in text.split(",")]
    if len(parts) != 4:
        raise ValueError("增益格式：P,I,D,F")
    return dict(zip(core.PARAMS, parts))


def gains_arg(args):
    gains = {}
    if getattr(args, "all", None):
        for p in core.PODS:
            gains[p] = parse_gains(args.all)
    for item in getattr(args, "set", None) or []:
        pod, text = item.split("=", 1)
        gains[pod.strip().upper()] = parse_gains(text)
    return gains


def cmd_tuner(args):
    if args.action == "status":
        print(json.dumps(api(args, "/api/tuner"), ensure_ascii=False, indent=1))
    else:
        r = api(args, "/api/tuner", {"action": args.action, "fresh": args.fresh, "stage": args.stage})
        print("OK" if r.get("ok") else "失敗：" + str(r.get("error")))


def cmd_config(args):
    cfg = api(args, "/api/config")
    if args.set:
        for item in args.set:
            key, raw = item.split("=", 1)
            try:
                value = json.loads(raw)
            except json.JSONDecodeError:
                value = raw
            node = cfg
            parts = key.split(".")
            for k in parts[:-1]:
                node = node[k]
            node[parts[-1]] = value
        r = api(args, "/api/config", cfg)
        if not r.get("ok"):
            sys.exit("設定失敗：" + str(r.get("error")))
        cfg = r["config"]
    print(json.dumps(cfg, ensure_ascii=False, indent=1))


def cmd_note(args):
    r = api(args, "/api/note", {"text": args.text, "seq": args.seq, "target": args.target})
    print(f"已寫入 {r['target']} seq {r['seq']}" if r.get("ok") else "失敗：" + str(r.get("error")))


def cmd_seed(args):
    r = api(args, "/api/seed", {"pod": args.pod.upper(), "gains": parse_gains(args.gains)})
    print("OK" if r.get("ok") else "失敗：" + str(r.get("error")))


def cmd_manual(args):
    r = api(args, "/api/manual-trial", {"gains": gains_arg(args), "label": args.label})
    print("已開始" if r.get("ok") else "失敗：" + str(r.get("error")))


def cmd_watch_inbox(args):
    """
    Claude 在背景跑這個：一有未讀留言就印出來並結束，Claude 會被叫醒處理（約 2 秒內）
    同時每次輪詢都帶 watch=1，儀表板據此顯示「Claude 在線」
    """
    deadline = time.time() + args.timeout if args.timeout > 0 else None
    while deadline is None or time.time() < deadline:
        try:
            box = core.http_json(args.server + "/api/inbox?watch=1", None, 5.0)
            unread = [m for m in box["messages"] if not m["read"]]
            if unread:
                print(f"使用者有 {len(unread)} 則新留言：")
                for m in unread:
                    print(f"  #{m['id']} {m['time']} 第 {m['round']} 輪：{m['text']}")
                return
        except core.RobotError:
            pass   # * 伺服器重開中：繼續等，不結束
        time.sleep(2)
    print("監看逾時，沒有新留言")


def cmd_inbox(args):
    """印出使用者在儀表板的未讀留言；沒加 --peek 就標為已讀（--reply 可附回覆，儀表板會顯示）"""
    box = api(args, "/api/inbox")
    unread = [m for m in box["messages"] if not m["read"]]
    if not unread:
        print("沒有未讀留言")
        return
    for m in unread:
        print(f"[留言 #{m['id']} {m['time']} 第 {m['round']} 輪] {m['text']}")
    if not args.peek:
        api(args, "/api/inbox/ack", {"ids": [m["id"] for m in unread], "reply": args.reply or ""})


# =====================================================================
# 4. 指令：report / wait
# =====================================================================

def cmd_report(args):
    """最近 N 輪摘要：每顆 pod 的目前最佳、分數趨勢、接受率、常見問題"""
    hist = api(args, "/api/history?since=0", timeout=15.0)
    status = api(args, "/api/tuner")
    trials = [t for t in hist["trials"] if t["kind"] == "auto"]
    if not trials:
        print("還沒有自動調參紀錄")
        print("狀態：", status.get("state"), status.get("message"))
        return
    recent = trials[-args.last:]
    first_round, last_round = recent[0]["round"], recent[-1]["round"]
    volts = [t["voltage"] for t in recent if t.get("voltage")]
    print(f"== 狀態 {status['state']}：{status['message']}  第 {status['round']}/{status['plannedRounds']} 輪 ==")
    print(f"視窗：第 {first_round}~{last_round} 輪  電壓 {min(volts):.2f}~{max(volts):.2f} V"
          f"  迴圈 {sum(t['loopHz'] for t in recent) / len(recent):.0f} Hz")
    fmt = lambda v, d=3: "-" if v is None else f"{v:.{d}f}"

    for pod in core.PODS:
        pub = status.get("pods", {}).get(pod)
        rows = [t["pods"][pod] for t in recent if pod in t["pods"]]
        explore = [r for r in rows if r["role"] == "explore"]
        acc = sum(1 for r in explore if r.get("accepted"))
        inc_rows = [r for r in rows if r["role"] in ("retest", "confirm", "locked")]
        first_inc = rows[0].get("incumbentAfter", {}).get("cost") if rows else None
        print(f"\n[{pod}]")
        if pub:
            g = pub["incumbent"]
            print(f"  目前最佳 P={g['kP']} I={g['kI']} D={g['kD']} F={g['kF']}"
                  f"  分數 {fmt(pub['incCost'])}（{pub['incSamples']} 次平均）  σ={pub['sigma']:.3f}"
                  f"  累計接受 {pub['accepts']}/{pub['tries']}")
        print(f"  視窗內：探索 {len(explore)} 次、接受 {acc} 次；視窗開頭最佳分數 {fmt(first_inc)}")
        if inc_rows:
            last = inc_rows[-1]
            bc = "  ".join(f"{core.BUCKET_LABELS[k]}={v:.3f}" for k, v in last["bucketCost"].items())
            print(f"  最佳組最近一次：分數 {fmt(last['cost'])}  {bc}")
            print(f"    大步穩定 {fmt(last['bigSettleSec'], 2)} s  過衝 {fmt(last['overshootPct'], 1)}%"
                  f"  振盪 {fmt(last['bigOscCount'], 1)}  小步穩態 {fmt(last['smallSseDeg'], 2)}°"
                  f"  抖動 {fmt(last['chatterHz'], 0)} Hz  未到位 {last['unsettledCount']}/{last['segmentCount']}")
            print(f"    問題：{'、'.join(last['issues'])}")
        best_explore = sorted((r for r in explore if r["cost"] is not None), key=lambda r: r["cost"])[:3]
        for r in best_explore:
            g = r["gains"]
            print(f"  探索前 3：{fmt(r['cost'])}  P={g['kP']} D={g['kD']} F={g['kF']} I={g['kI']}  ({r['reason']})")


def cmd_wait(args):
    """等到 tuner 完成第 N 輪，或狀態不是 running/waiting（例如暫停、錯誤、完成），或使用者有新留言"""
    deadline = time.time() + args.timeout
    last_msg = ""
    while time.time() < deadline:
        # * 使用者留言優先：一有未讀就提早結束，讓 Claude 馬上處理
        unread = [m for m in api(args, "/api/inbox")["messages"] if not m["read"]]
        if unread:
            print(f"使用者有 {len(unread)} 則新留言（用 inbox 讀取）：")
            for m in unread:
                print(f"  #{m['id']} {m['text']}")
            return
        s = api(args, "/api/tuner")
        if s["round"] >= args.round:
            print(f"到達第 {s['round']} 輪（{s['state']}）")
            return
        if s["state"] not in ("running", "waiting"):
            print(f"狀態 {s['state']}：{s['message']}  第 {s['round']} 輪")
            if s.get("lastError"):
                print("最後錯誤：", s["lastError"][-800:])
            return
        if s["state"] == "waiting" and s["message"] != last_msg:
            print("等待中：", s["message"], flush=True)
            last_msg = s["message"]
        time.sleep(3)
    s = api(args, "/api/tuner")
    print(f"逾時，目前第 {s['round']} 輪（{s['state']}：{s['message']}）")


# =====================================================================
# 5. 進入點
# =====================================================================

def main():
    ap = argparse.ArgumentParser(description="Swerve 轉向 PIDF 即時調參")
    ap.add_argument("--robot", default=DEFAULT_ROBOT, help="機器 API 網址")
    ap.add_argument("--server", default=DEFAULT_SERVER, help="serve 的網址")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("serve")
    p.add_argument("--port", type=int, default=8765)
    p.set_defaults(func=cmd_serve)

    p = sub.add_parser("mock")
    p.add_argument("--port", type=int, default=8199)
    p.add_argument("--profile", choices=["real", "light"], default="real",
                   help="pod 物理參數：real = 照實機手感擬合（預設）、light = 舊的小摩擦假設")
    p.set_defaults(func=lambda a: __import__("mock_robot").run_mock(a.port, a.profile))

    p = sub.add_parser("tuner")
    p.add_argument("action", choices=["status", "start", "pause", "resume", "stop"])
    p.add_argument("--fresh", action="store_true", help="只備份並清掉這個階段的紀錄，從第 1 輪重新開始")
    p.add_argument("--stage", choices=["pidf", "heading"], default="pidf",
                   help="start 用：要跑哪個階段（一次只跑一個，跑完就停）")
    p.set_defaults(func=cmd_tuner)

    p = sub.add_parser("config")
    p.add_argument("--set", action="append", help="key.path=JSON 值，例如 trial.holdSec=1.0")
    p.set_defaults(func=cmd_config)

    p = sub.add_parser("note")
    p.add_argument("--text", required=True)
    p.add_argument("--seq", type=int)
    p.add_argument("--target", choices=["auto", "pidf", "heading"], default="auto",
                   help="寫到 PIDF 或 heading 紀錄（auto = 依目前階段）")
    p.set_defaults(func=cmd_note)

    p = sub.add_parser("seed")
    p.add_argument("--pod", required=True)
    p.add_argument("--gains", required=True, help="P,I,D,F")
    p.set_defaults(func=cmd_seed)

    p = sub.add_parser("manual")
    p.add_argument("--all", help="四顆共用 P,I,D,F")
    p.add_argument("--set", action="append", help="單顆：FL=P,I,D,F")
    p.add_argument("--label")
    p.set_defaults(func=cmd_manual)

    p = sub.add_parser("inbox")
    p.add_argument("--peek", action="store_true", help="只看不標已讀")
    p.add_argument("--reply", help="標已讀時附上回覆（顯示在儀表板）")
    p.set_defaults(func=cmd_inbox)

    p = sub.add_parser("watch-inbox")
    p.add_argument("--timeout", type=float, default=0, help="最多等幾秒（0 = 一直等）")
    p.set_defaults(func=cmd_watch_inbox)

    p = sub.add_parser("report")
    p.add_argument("--last", type=int, default=25)
    p.set_defaults(func=cmd_report)

    p = sub.add_parser("wait")
    p.add_argument("--round", type=int, required=True)
    p.add_argument("--timeout", type=float, default=540)
    p.set_defaults(func=cmd_wait)

    args = ap.parse_args()
    args.robot = args.robot.rstrip("/")
    args.server = args.server.rstrip("/")
    args.func(args)


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")   # * Windows 主控台印中文
    main()
