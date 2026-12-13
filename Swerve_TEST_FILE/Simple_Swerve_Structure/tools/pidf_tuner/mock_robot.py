"""
模擬機器（沒接機器時測試整套流程用），API 與 PidfLiveTuner.java 相同

    模型：功率 → 伺服轉速一階追隨（時間常數 tau），含靜摩擦、感測雜訊、電池慢慢掉電。
    PIDF 算法與 SwerveModule.calculateTurn() 相同（死區 1°、F × sign(誤差)）。

    開迴路測試（POST /api/podtest，分階段調參用）：
      ramp  ：功率從 0 慢慢加大，pod 轉超過 moveDeg 就記下當下功率（起動功率 → kF），正反各一次
      relay ：先用 PIDF 回到 centerDeg，再用 ±(偏置 + d) 的繼電器讓 pod 小幅振盪（量 Ku、Tu）

    Heading hold：底盤原地轉的簡化模型（指令延遲 + 一階追隨 + 低速靜摩擦），
    搖桿 / heading hold 邏輯照抄 SwerveJoystickCmd.execute() 4-2 ~ 4-4 與 7.。

分區：
    1. 單顆 pod 模型
    1-1 底盤旋轉 + 搖桿 / heading hold 模型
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

# * 每顆 pod 的物理參數：(最高轉速 deg/s, 速度時間常數 s, 起動功率)
# *   real ：照實機手調結果擬合（P 0.2 已偏快、F 約 0.5、D 0.01~0.02 稍好），預設用這組
# *   light：早期的假設（摩擦很小、要很大的 P），只留著比較用
# ! real 是用手感反推的，不是實測；上實機後以 A 斜坡 / B 繼電器量到的值為準
POD_PROFILES = {
    "real": {"FL": (1400, 0.08, 0.46), "FR": (1300, 0.085, 0.48), "BL": (1450, 0.075, 0.45), "BR": (1350, 0.08, 0.47)},
    "light": {"FL": (520, 0.06, 0.05), "FR": (480, 0.07, 0.06), "BL": (540, 0.055, 0.045), "BR": (500, 0.065, 0.07)},
}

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
        self.prev_angle = self.angle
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
# 1-1 底盤旋轉 + 搖桿 / heading hold 模型
# =====================================================================

class MockChassis:
    DEADBAND = 0.08            # OIConstants.kDeadband
    TURN_LIMIT_PER_SEC = 5.0   # DriveConstants.kTeleDriveMaxAngularAccelerationUnitsPerSecond
    MAX_TURN_RAD_S = 6.0       # 約 DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond
    CMD_DELAY_SEC = 0.04       # 轉向 pod 轉到位的延遲
    TAU_SEC = 0.12             # 底盤角速度追隨時間常數
    STICTION_DPS = 6.0         # 指令低於這個角速度時轉不動（地毯靜摩擦）

    def __init__(self):
        self.yaw = 0.0           # 單位 deg，不包角
        self.rate = 0.0          # 單位 deg/s
        self.queue = []          # (時間, 指令 deg/s)
        self.now = 0.0
        self.cmd = 0.0           # 延遲後實際生效的指令，單位 deg/s
        self.gains = {"kP": 3.0, "maxOmegaDegPerSec": 180.0, "toleranceDeg": 1.5, "delaySec": 0.15}
        self.limiter = 0.0
        self.enabled = False
        self.holding = False
        self.target = 0.0        # 單位 deg，不包角
        self.release_t = 0.0
        self.omega_out = 0.0     # 單位 deg/s

    def hold_at(self, target_deg):
        self.enabled, self.holding, self.target = True, True, target_deg

    def execute(self, stick, dt):
        """照抄 SwerveJoystickCmd：死區 → 限制器 → heading hold"""
        raw = stick if abs(stick) > self.DEADBAND else 0.0
        step = self.TURN_LIMIT_PER_SEC * dt
        self.limiter += max(-step, min(step, raw - self.limiter))
        turn = self.limiter * self.MAX_TURN_RAD_S   # 單位 rad/s
        g = self.gains
        if not self.enabled or raw != 0.0:
            self.holding, self.target, self.release_t = False, self.yaw, 0.0
        else:
            if not self.holding:
                self.target = self.yaw
                if turn != 0.0:
                    self.release_t = 0.0
                else:
                    self.release_t += dt
                if self.release_t < g["delaySec"]:
                    self.omega_out = math.degrees(turn)
                    return
                self.holding = True
            err = self.target - self.yaw
            if abs(err) < g["toleranceDeg"]:
                turn = 0.0
            else:
                omega = g["kP"] * math.radians(err)
                lim = math.radians(g["maxOmegaDegPerSec"])
                turn = max(-lim, min(lim, omega))
        self.omega_out = math.degrees(turn)

    def physics(self, dt):
        self.now += dt
        self.queue.append((self.now, self.omega_out))
        while self.queue and self.queue[0][0] <= self.now - self.CMD_DELAY_SEC:
            self.cmd = self.queue.pop(0)[1]
        cmd = self.cmd
        if abs(cmd) < self.STICTION_DPS:
            cmd = 0.0
        self.rate += (cmd - self.rate) * min(1.0, dt / self.TAU_SEC)
        self.yaw += (self.rate + random.gauss(0, 0.3)) * dt


# =====================================================================
# 2. 伺服器
# =====================================================================

def run_mock(port, profile="real"):
    pods = [MockPod(name, *POD_PROFILES[profile][name]) for name in PODS]
    chassis = MockChassis()
    lock = threading.Lock()
    st = {"ptest": None, "htrial": None, "mode": "IDLE", "target": 0.0, "trial": None, "last_id": 0, "last_json": None,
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
                pt = st["ptest"]
                for p in pods:
                    if pt is None:
                        p.control(st["target"], dt, enabled)
                    p.prev_angle = p.angle
                    p.physics(dt)
                if pt is not None:
                    podtest_step(pt)
                heading_step(dt)
                chassis.physics(dt)
                tr = st["trial"]
                if tr:
                    tr["rows"].append([round(time.time() - tr["start"], 4), st["target"]]
                                      + [round(p.angle, 3) for p in pods] + [round(p.power, 4) for p in pods])

    def podtest_step(pt):
        """開迴路測試的一圈：算下一圈的功率並記錄（對應 PidfLiveTuner 6-7）"""
        t = time.time() - pt["start"]
        for p, ps in zip(pods, pt["pods"]):
            ps["travel"] += wrap_deg(p.angle - p.prev_angle)
        if t >= pt["total"]:
            st["last_json"] = podtest_json(pt)
            st["last_id"], st["ptest"], st["mode"] = pt["id"], None, "IDLE"
            for p in pods:
                p.power = 0.0
            return
        if pt["type"] == "ramp":
            seg = 0 if t < pt["rampSec"] else (1 if t < pt["rampSec"] + pt["gapSec"] else 2)
            for p, ps in zip(pods, pt["pods"]):
                if seg == 1:
                    p.power, ps["travel"] = 0.0, 0.0
                    continue
                sign = 1.0 if seg == 0 else -1.0
                key = "pos" if seg == 0 else "neg"
                tt = t if seg == 0 else t - pt["rampSec"] - pt["gapSec"]
                if ps[key] is None and abs(ps["travel"]) > pt["moveDeg"]:
                    ps[key] = abs(p.power)
                p.power = 0.0 if ps[key] is not None else sign * min(pt["maxPower"], pt["ratePerSec"] * tt)
        else:
            st["target"] = pt["centerDeg"]
            for p, ps in zip(pods, pt["pods"]):
                if t < pt["settleSec"]:
                    p.control(pt["centerDeg"], 0.008, True)
                    continue
                err = wrap_deg(pt["centerDeg"] - p.angle)
                if err > pt["hysteresisDeg"]:
                    ps["sign"] = 1.0
                elif err < -pt["hysteresisDeg"]:
                    ps["sign"] = -1.0
                p.power = ps["sign"] * min(1.0, ps["bias"] + pt["amplitude"])
        pt["rows"].append([round(t, 4), st["target"]] + [round(p.angle, 3) for p in pods]
                          + [round(p.power, 4) for p in pods])

    def podtest_json(pt):
        out = {"ok": True, "id": pt["id"], "done": True, "kind": "podtest", "type": pt["type"],
               "params": pt["params"], "voltageStart": pt["v0"], "voltageEnd": st["voltage"], "pods": PODS,
               "columns": ["tSec", "targetDeg"] + [p + "_angleDeg" for p in PODS] + [p + "_power" for p in PODS],
               "rows": pt["rows"]}
        if pt["type"] == "ramp":
            out["breakaway"] = {p.name: {"pos": ps["pos"], "neg": ps["neg"]} for p, ps in zip(pods, pt["pods"])}
        return out

    def heading_step(dt):
        """heading hold 測試（對應 PidfLiveTuner 6-5）"""
        tr = st["htrial"]
        if not tr:
            chassis.omega_out = 0.0
            return
        t = time.time() - tr["start"]
        if t >= tr["total"]:
            st["last_json"] = heading_json(tr)
            st["last_id"], st["htrial"], st["mode"] = tr["id"], None, "IDLE"
            chassis.omega_out = 0.0
            return
        k = -1
        for i, ev in enumerate(tr["events"]):
            if t >= ev["startSec"]:
                k = i
        if k != tr["cur"]:
            tr["cur"] = k
            if tr["events"][k]["type"] == "step":
                chassis.hold_at(chassis.target + tr["events"][k]["deltaDeg"])
        stick = 0.0
        if k >= 0:
            ev = tr["events"][k]
            if ev["type"] == "release" and t - ev["startSec"] < ev["turnSec"]:
                stick = ev["stick"]
        chassis.execute(stick, dt)
        tr["rows"].append([round(t, 4), k, round(chassis.yaw - tr["yaw0"], 3), round(chassis.target - tr["yaw0"], 3),
                           1 if chassis.holding else 0, round(chassis.omega_out, 3), stick])

    def heading_json(tr):
        return {"ok": True, "id": tr["id"], "done": True, "kind": "heading", "settleSec": tr["settleSec"],
                "voltageStart": tr["v0"], "voltageEnd": st["voltage"], "fault": None, "gains": tr["gains"],
                "events": tr["events"],
                "columns": ["tSec", "event", "headingDeg", "targetDeg", "holding", "omegaDegPerSec", "stick"],
                "rows": tr["rows"]}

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
                tr = st["trial"] or st["htrial"] or st["ptest"]
                prog = (time.time() - tr["start"]) / tr["total"] if tr else 0
                if self.path.startswith("/api/state"):
                    return self._send(200, {
                        "ok": True, "mode": st["mode"], "started": True, "loopHz": 125.0,
                        "voltage": st["voltage"], "runtimeSec": time.time() - st["t0"],
                        "targetDeg": st["target"], "runningTrialId": tr["id"] if tr else 0,
                        "trialProgress": prog, "lastTrialId": st["last_id"],
                        "gyro": "MOCK", "headingDeg": chassis.yaw,
                        "headingTargetDeg": chassis.target if chassis.holding else None,
                        "headingHold": dict(chassis.gains),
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
                if self.path == "/api/podtest":
                    if st["trial"] or st["htrial"] or st["ptest"]:
                        return self._send(409, {"ok": False, "error": "trial running"})
                    st["gen"] += 1
                    kind = body.get("type")
                    pt = {"id": st["gen"], "type": kind, "start": time.time(), "rows": [], "v0": st["voltage"],
                          "params": body}
                    if kind == "ramp":
                        rate, mx = float(body.get("ratePerSec", 0.08)), float(body.get("maxPower", 0.3))
                        pt.update(ratePerSec=rate, maxPower=mx, moveDeg=float(body.get("moveDeg", 5.0)),
                                  rampSec=mx / rate, gapSec=0.5,
                                  pods=[{"travel": 0.0, "pos": None, "neg": None} for _ in pods])
                        pt["total"] = 2 * pt["rampSec"] + pt["gapSec"]
                    elif kind == "relay":
                        bias = body.get("biasPower") or {}
                        pt.update(centerDeg=float(body.get("centerDeg", 0.0)), settleSec=float(body.get("settleSec", 1.0)),
                                  amplitude=float(body.get("amplitude", 0.12)),
                                  hysteresisDeg=float(body.get("hysteresisDeg", 1.5)),
                                  pods=[{"travel": 0.0, "sign": 1.0, "bias": float(bias.get(p.name, 0.0))} for p in pods])
                        pt["total"] = pt["settleSec"] + float(body.get("durationSec", 3.0))
                    else:
                        return self._send(400, {"ok": False, "error": "type must be ramp or relay"})
                    st["ptest"], st["mode"] = pt, "PODTEST"
                    return self._send(200, {"ok": True, "trialId": pt["id"], "totalSec": pt["total"]})
                if self.path == "/api/heading/gains":
                    if st["trial"] or st["htrial"]:
                        return self._send(409, {"ok": False, "error": "trial running"})
                    chassis.gains.update({k: float(v) for k, v in body.items() if k in chassis.gains})
                    return self._send(200, {"ok": True})
                if self.path == "/api/heading/trial":
                    if st["trial"] or st["htrial"]:
                        return self._send(409, {"ok": False, "error": "trial running"})
                    st["gen"] += 1
                    settle = float(body.get("settleSec", 0.8))
                    events, t0 = [], settle
                    for ev in body["events"]:
                        ev = dict(ev, startSec=t0)
                        t0 += ev["holdSec"] + (ev.get("turnSec", 0) if ev["type"] == "release" else 0)
                        events.append(ev)
                    chassis.hold_at(chassis.yaw)
                    chassis.limiter = 0.0
                    tr = {"id": st["gen"], "events": events, "settleSec": settle, "start": time.time(),
                          "total": t0, "rows": [], "cur": -1, "yaw0": chassis.yaw, "v0": st["voltage"],
                          "gains": dict(chassis.gains)}
                    st["htrial"], st["mode"] = tr, "HEADING_TRIAL"
                    return self._send(200, {"ok": True, "trialId": tr["id"], "totalSec": tr["total"]})
                if self.path == "/api/hold":
                    st["trial"], st["mode"], st["target"] = None, "HOLD", float(body["targetDeg"])
                    return self._send(200, {"ok": True})
                if self.path == "/api/stop":
                    st["trial"], st["htrial"], st["ptest"], st["mode"] = None, None, None, "IDLE"
                    for p in pods:
                        p.power = 0.0
                    return self._send(200, {"ok": True})
            self._send(404, {"ok": False, "error": "unknown"})

    threading.Thread(target=loop, daemon=True).start()
    print(f"模擬機器（pod 參數 {profile}）：http://127.0.0.1:{port}", flush=True)
    ThreadingHTTPServer(("127.0.0.1", port), Handler).serve_forever()
