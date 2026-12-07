"""
模擬機器（沒接機器時測試整套流程用），API 與 PidfLiveTuner.java 相同

    模型：功率 → 伺服轉速一階追隨（時間常數 tau），含靜摩擦、感測雜訊、電池慢慢掉電。
    PIDF 算法與 SwerveModule.calculateTurn() 相同（死區 1°、F × sign(誤差)）。

分區：
    1. 單顆 pod 模型
    2. 伺服器
"""

import json
import math
import random
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from tuner_core import PODS, wrap_deg


# =====================================================================
# 1. 單顆 pod 模型
# =====================================================================

class MockPod:
    def __init__(self, name, max_speed_dps, tau, stiction):
        self.name = name
        self.max_speed = max_speed_dps   # 單位 deg/s：功率 1 的穩態轉速
        self.tau = tau                   # 單位 s：速度時間常數
        self.stiction = stiction         # 低於這個功率轉不動
        self.angle = random.uniform(-30, 30)
        self.vel = 0.0
        self.gains = {"kP": 0.15, "kI": 0.0, "kD": 0.0, "kF": 0.0}
        self.power = 0.0
        self.prev_err = None
        self.integral = 0.0

    def control(self, target_deg, dt, enabled):
        meas = self.angle + random.gauss(0, 0.15)
        err = math.radians(wrap_deg(target_deg - meas))
        if not enabled or abs(err) < math.radians(1.0):
            self.power, self.prev_err, self.integral = 0.0, None, 0.0
            return
        g = self.gains
        d = 0.0 if self.prev_err is None else (err - self.prev_err) / dt
        self.integral += err * dt
        self.prev_err = err
        out = g["kP"] * err + g["kI"] * self.integral + g["kD"] * d + g["kF"] * (1 if err > 0 else -1)
        self.power = max(-1.0, min(1.0, out))

    def physics(self, dt):
        p = self.power
        eff = 0.0 if abs(p) < self.stiction else (abs(p) - self.stiction) / (1 - self.stiction) * (1 if p > 0 else -1)
        self.vel += (eff * self.max_speed - self.vel) * min(1.0, dt / self.tau)
        if eff == 0.0 and abs(self.vel) < 30:
            self.vel = 0.0
        self.angle = wrap_deg(self.angle + self.vel * dt)


# =====================================================================
# 2. 伺服器
# =====================================================================

def run_mock(port):
    pods = [MockPod("FL", 520, 0.06, 0.05), MockPod("FR", 480, 0.07, 0.06),
            MockPod("BL", 540, 0.055, 0.045), MockPod("BR", 500, 0.065, 0.07)]
    lock = threading.Lock()
    st = {"mode": "IDLE", "target": 0.0, "trial": None, "last_id": 0, "last_json": None,
          "gen": 0, "t0": time.time(), "voltage": 13.2}

    def loop():
        dt = 0.008   # 約 125 Hz
        while True:
            time.sleep(dt)
            with lock:
                st["voltage"] = max(11.0, st["voltage"] - dt * 0.00005)
                tr = st["trial"]
                if tr:
                    t = time.time() - tr["start"]
                    if t >= tr["total"]:
                        st["last_json"] = trial_json(tr)
                        st["last_id"], st["trial"], st["mode"] = tr["id"], None, "IDLE"
                    else:
                        k = int((t - tr["settleSec"]) / tr["holdSec"]) if t >= tr["settleSec"] else -1
                        st["target"] = tr["startDeg"] if k < 0 else tr["stepsDeg"][min(k, len(tr["stepsDeg"]) - 1)]
                enabled = st["mode"] in ("HOLD", "TRIAL")
                for p in pods:
                    p.control(st["target"], dt, enabled)
                    p.physics(dt)
                tr = st["trial"]
                if tr:
                    tr["rows"].append([round(time.time() - tr["start"], 4), st["target"]]
                                      + [round(p.angle, 3) for p in pods] + [round(p.power, 4) for p in pods])

    def trial_json(tr):
        return {"ok": True, "id": tr["id"], "done": True, "startDeg": tr["startDeg"], "holdSec": tr["holdSec"],
                "settleSec": tr["settleSec"], "voltageStart": tr["v0"], "voltageEnd": st["voltage"],
                "stepsDeg": tr["stepsDeg"], "pods": PODS, "gains": tr["gains"],
                "columns": ["tSec", "targetDeg"] + [p + "_angleDeg" for p in PODS] + [p + "_power" for p in PODS],
                "rows": tr["rows"]}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, status, obj):
            body = json.dumps(obj).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            with lock:
                tr = st["trial"]
                prog = (time.time() - tr["start"]) / tr["total"] if tr else 0
                if self.path.startswith("/api/state"):
                    return self._send(200, {
                        "ok": True, "mode": st["mode"], "started": True, "loopHz": 125.0,
                        "voltage": st["voltage"], "runtimeSec": time.time() - st["t0"],
                        "targetDeg": st["target"], "runningTrialId": tr["id"] if tr else 0,
                        "trialProgress": prog, "lastTrialId": st["last_id"],
                        "pods": [{"name": p.name, "angleDeg": p.angle, "errorDeg": wrap_deg(st["target"] - p.angle),
                                  "power": p.power, **p.gains, "offsetSource": "MOCK"} for p in pods]})
                if self.path.startswith("/api/trial/result"):
                    tid = int(self.path.split("id=")[1])
                    if tid == st["last_id"]:
                        return self._send(200, st["last_json"])
                    return self._send(200, {"ok": True, "id": tid, "done": False, "progress": prog})
            self._send(404, {"ok": False, "error": "unknown"})

        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
            with lock:
                if self.path == "/api/gains":
                    if st["trial"]:
                        return self._send(409, {"ok": False, "error": "trial running"})
                    for p in pods:
                        g = body.get(p.name) or body.get("ALL")
                        if g:
                            p.gains.update({k: float(v) for k, v in g.items() if v is not None})
                    return self._send(200, {"ok": True})
                if self.path == "/api/trial":
                    st["gen"] += 1
                    hold, settle = body.get("holdSec", 1.0), body.get("settleSec", 1.0)
                    tr = {"id": st["gen"], "stepsDeg": body["stepsDeg"], "holdSec": hold, "settleSec": settle,
                          "startDeg": body.get("startDeg", 0.0), "start": time.time(), "rows": [],
                          "total": settle + hold * len(body["stepsDeg"]), "v0": st["voltage"],
                          "gains": {p.name: dict(p.gains) for p in pods}}
                    st["trial"], st["mode"] = tr, "TRIAL"
                    return self._send(200, {"ok": True, "trialId": tr["id"], "totalSec": tr["total"]})
                if self.path == "/api/hold":
                    st["trial"], st["mode"], st["target"] = None, "HOLD", float(body["targetDeg"])
                    return self._send(200, {"ok": True})
                if self.path == "/api/stop":
                    st["trial"], st["mode"] = None, "IDLE"
                    return self._send(200, {"ok": True})
            self._send(404, {"ok": False, "error": "unknown"})

    threading.Thread(target=loop, daemon=True).start()
    print(f"模擬機器：http://127.0.0.1:{port}", flush=True)
    ThreadingHTTPServer(("127.0.0.1", port), Handler).serve_forever()
