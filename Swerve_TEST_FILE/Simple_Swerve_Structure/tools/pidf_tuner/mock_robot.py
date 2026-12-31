"""
模擬機器：沒有機器時，用來把整套調參流程走一遍（網址與格式跟 SwerveTuner.java 相同）

    python mock_robot.py --port 8199
    python pidf_tuner.py --robot http://127.0.0.1:8199 state

跟真的機器一樣的部分：
    轉向控制     TurnController.java 逐行照抄（改了那邊，這裡也要改）
    heading hold JoystickDrive.applyHeadingHold / limitTurnReversal 照抄
    保護         斷線自動停車、卡住中止、同時只能跑一個測試

! 伺服、馬達、車重都是假設值：可以練習流程、比較兩組增益誰好，調出來的數字不能直接用在實車

分區：
    1. 轉向控制（TurnController.java）
    2. 假的伺服與底盤
    3. 假的機器：主迴圈與四種測試
    4. 網路服務
    5. 進入點
"""

import argparse
import json
import math
import random
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from pidf_tuner import GAINS, OPMODE, PODS, constants_values

LOOP_SEC = 0.01            # 單位 s：迴圈時間（100 Hz）


def clamp(value, low, high):
    return max(low, min(value, high))


def wrap(rad):
    return (rad + math.pi) % (2 * math.pi) - math.pi


def sign(value):
    return (value > 0) - (value < 0)


# =====================================================================
# 1. 轉向控制（TurnController.java 逐行照抄，常數名稱也一樣）
# =====================================================================

kMaxDtSec, kMinDtSec = 0.1, 0.001
kTargetJumpRad = math.radians(15.0)
kTargetRateFilterSec, kWheelRateFilterSec = 0.03, 0.012
kSoftPower, kBoostSoftPower = 0.015, 0.01
kHoldMaxRadPerSec = 1.2
kBoostMoveRad, kStallMoveRad = math.radians(1.5), math.radians(4.0)
kBoostDelaySec, kBoostPowerPerSec, kBoostMaxPower = 0.03, 1.0, 0.3
kStallGiveUpSec, kStallRestSec = 1.0, 0.25
# Constants.ModuleConstants
kTurningDeadbandRad, kTurningLeaveRad = math.radians(1.0), math.radians(2.0)
kServoMaxRadPerSec = math.radians(60.0) / 0.12
kTurnHalfSpeedPower = 0.12   # Constants 2-6 的「半速功率」


class TurnController:
    def __init__(self):
        self.lastTarget = self.lastCurrent = self.targetRate = self.wheelRate = 0.0
        self.reset()

    def reset(self):
        self.fresh = True
        self.holding = False
        self.clearStall(self.lastCurrent)

    def clearStall(self, current):
        self.boostAnchor = self.stallAnchor = current
        self.boostSec = self.stallSec = 0.0
        self.stalled = False

    def calculate(self, target, current, dtSec, gains):
        if math.isnan(target) or math.isnan(current):
            self.reset()
            return 0.0
        error = wrap(target - current)
        if dtSec > kMaxDtSec:
            self.fresh = True
        dt = kMinDtSec if self.fresh else max(dtSec, kMinDtSec)

        # 2-1 目標轉速與輪子轉速
        if self.fresh:
            self.targetRate = self.wheelRate = 0.0
            self.clearStall(current)
        else:
            targetStep = wrap(target - self.lastTarget)
            jumped = abs(targetStep) > kTargetJumpRad
            if jumped:
                self.boostSec = 0.0
                if self.stallSec > kStallGiveUpSec:
                    self.stallSec = 0.0
            rate = 0.0 if jumped else self.clampRate(targetStep / dt)
            self.targetRate += (rate - self.targetRate) * self.lowPass(dt, kTargetRateFilterSec)
            self.wheelRate += ((self.clampRate(wrap(current - self.lastCurrent) / dt) - self.wheelRate)
                               * self.lowPass(dt, kWheelRateFilterSec))
        self.lastTarget = target
        self.lastCurrent = current
        self.fresh = False

        # 2-2 死區遲滯
        self.holding = (abs(error) < kTurningLeaveRad if self.holding else
                        abs(error) < kTurningDeadbandRad and abs(self.wheelRate) < kHoldMaxRadPerSec
                        and abs(self.targetRate) < kHoldMaxRadPerSec)
        if self.holding:
            self.clearStall(current)
            return 0.0

        # 2-3 PD + 目標轉速前饋
        u = (gains["kP"] * error + gains["kD"] * (self.targetRate - self.wheelRate)
             + 2.0 * max(0.0, kTurnHalfSpeedPower - gains["kF"]) * self.targetRate / kServoMaxRadPerSec)

        # 2-4 卡住加力
        if abs(wrap(current - self.stallAnchor)) > kStallMoveRad:
            self.clearStall(current)
        if abs(wrap(current - self.boostAnchor)) > kBoostMoveRad:
            self.boostAnchor = current
            self.boostSec = 0.0
        self.boostSec += dt
        self.stallSec += dt
        if self.stallSec > kStallGiveUpSec:
            self.stalled = True
            self.boostSec = 0.0
            if self.stallSec > kStallGiveUpSec + kStallRestSec:
                self.stallSec = kStallGiveUpSec - kStallRestSec
            return 0.0
        boost = clamp((self.boostSec - kBoostDelaySec) * kBoostPowerPerSec, 0.0, kBoostMaxPower)

        # 2-5 起動功率的方向跟著 u
        return clamp(u + gains["kF"] * clamp(u / kSoftPower, -1.0, 1.0)
                     + boost * clamp(u / kBoostSoftPower, -1.0, 1.0), -1.0, 1.0)

    @staticmethod
    def clampRate(rate):
        return clamp(rate, -kServoMaxRadPerSec, kServoMaxRadPerSec)

    @staticmethod
    def lowPass(dtSec, filterSec):
        return 1.0 - math.exp(-dtSec / filterSec)


# =====================================================================
# 2. 假的伺服與底盤
# =====================================================================

SERVO_START = {"FL": 0.04, "FR": 0.05, "BL": 0.03, "BR": 0.06}       # 起動功率：每顆不同，要用 ramp 量出來
SERVO_FULL_POWER = 0.20                                              # 達到全速的功率（跟 RobotPhysics.java 一樣）
SERVO_MAX_DPS = {"FL": 500, "FR": 470, "BL": 510, "BR": 450}         # 全速時的轉速
SERVO_TAU_SEC = 0.060                                                # 伺服反應時間
SERVO_FRAME_SEC = 0.02                                               # 伺服每 20 ms 才收到一次新功率
ENCODER_NOISE_RAD = math.radians(0.4)

WHEEL_XY = {"FL": (0.1125, 0.131), "FR": (0.1125, -0.131), "BL": (-0.1125, 0.131), "BR": (-0.1125, -0.131)}
LEVER_M = math.hypot(0.1125, 0.131)
MAX_MPS = 2.094
STALL_N = 36.7                                    # 每輪 12 V 堵轉推力
FRICTION, STICTION = 0.06, 0.08                   # 每輪摩擦，換算成功率（動、靜）
MASS_KG, INERTIA = 12.0 + 4 * 1.2, 0.30 + 4 * 1.2 * LEVER_M ** 2     # 含馬達轉子
BATTERY_V, BATTERY_OHM = 12.8, 0.10


class Pod:
    """一顆模組：轉向伺服 + 驅動馬達功率"""

    def __init__(self, name, gains, jammed):
        self.name, self.gains, self.jammed = name, gains, jammed
        self.controller = TurnController()
        self.angle = math.radians(random.uniform(-3, 3))
        self.rate = 0.0
        self.sensed = self.angle          # 編碼器讀到的角度（有雜訊）
        self.turnPower = self.drivePower = self.applied = 0.0
        self.target, self.flipped = 0.0, False

    def turn_only(self, target, dt):
        self.target, self.drivePower = target, 0.0
        self.turnPower = self.controller.calculate(target, self.sensed, dt, self.gains)

    def open_loop(self, power):
        self.turnPower, self.drivePower = power, 0.0
        self.controller.reset()

    def stop(self):
        self.open_loop(0.0)

    def set_desired(self, angle, power, dt):
        """SwerveModule.applyState：選比較近的那一邊，必要時馬達反轉"""
        target = wrap(angle + math.pi if self.flipped else angle)
        if abs(wrap(target - self.sensed)) > math.pi / 2 + math.radians(15.0):
            self.flipped = not self.flipped
            target = wrap(target + math.pi)
        self.target = target
        self.turnPower = self.controller.calculate(target, self.sensed, dt, self.gains)
        self.drivePower = clamp(-power if self.flipped else power, -1.0, 1.0)

    def physics(self, dt):
        # 起動功率當成摩擦（跟 RobotPhysics.java 3-3 一樣）：斷電時摩擦會幫忙煞住
        start, top = SERVO_START[self.name], math.radians(SERVO_MAX_DPS[self.name])
        friction = top * start / (SERVO_FULL_POWER - start)
        push = clamp(self.applied / SERVO_FULL_POWER, -1.0, 1.0) * (top + friction)
        rate = self.rate + (push - self.rate) * dt / SERVO_TAU_SEC
        step = friction * dt / SERVO_TAU_SEC
        self.rate = 0.0 if self.jammed or abs(rate) <= step else rate - sign(rate) * step
        self.angle += self.rate * dt


class Chassis:
    """底盤只算兩個方向：前後、旋轉"""

    def __init__(self, pods):
        self.pods = pods
        self.forward = self.speed = self.heading = self.omega = 0.0
        self.volts = BATTERY_V

    def wheel_speed(self, pod):
        """輪子沿目前輪向的速度"""
        x, y = WHEEL_XY[pod.name]
        return ((self.speed - self.omega * y) * math.cos(pod.angle) + self.omega * x * math.sin(pod.angle))

    def physics(self, dt):
        force = torque = 0.0
        amps = 0.5
        for pod in self.pods:
            x, y = WHEEL_XY[pod.name]
            power, emf = pod.drivePower, self.wheel_speed(pod) / MAX_MPS
            net = power * self.volts / 12.0 - emf
            if power * emf > 0 and net * power < 0:
                net = 0.0                 # * REV Hub：同方向、功率不夠快時只會滑行，不會煞車
            amps += max(0.0, net * power) * 9.2
            force += net * STALL_N * math.cos(pod.angle)
            torque += net * STALL_N * (x * math.sin(pod.angle) - y * math.cos(pod.angle))
        self.speed = self.with_friction(self.speed, force / MASS_KG, 4 * STALL_N / MASS_KG, 0.002, dt)
        self.omega = self.with_friction(self.omega, torque / INERTIA, 4 * STALL_N * LEVER_M / INERTIA, 0.01, dt)
        self.forward += self.speed * dt
        self.heading += self.omega * dt
        self.volts = BATTERY_V - amps * BATTERY_OHM

    @staticmethod
    def with_friction(speed, accel, unit, still, dt):
        """加速度 accel 再扣掉摩擦；推不動就停在 0"""
        speed += accel * dt
        friction = (STICTION if abs(speed - accel * dt) < still else FRICTION) * unit * dt
        return 0.0 if abs(speed) <= friction else speed - sign(speed) * friction


# =====================================================================
# 3. 假的機器：主迴圈與四種測試（對照 SwerveTuner.java）
# =====================================================================

POD_COLUMNS = ["tSec", "targetDeg"] + [p + "_deg" for p in PODS] + [p + "_power" for p in PODS]
MAX_GAIN = {"kP": 3.0, "kD": 0.3, "kF": 0.9}
MAX_OMEGA, HOLD_TOLERANCE_RAD, ENGAGE, MAX_WAIT_SEC = math.pi, math.radians(1.5), 0.2, 1.0   # OIConstants


class BadRequest(Exception):
    """參數不對 → 400"""


class Busy(Exception):
    """現在不能做 → 409"""


def read_range(data, key, low, high, fallback=None):
    value = data.get(key, fallback)
    if not isinstance(value, (int, float)) or not low <= value <= high:
        raise BadRequest(f"{key} 要在 {low} ~ {high}")
    return value


class Robot:
    def __init__(self, jam):
        constants = constants_values("oneShooter")
        self.pods = [Pod(name, dict(zip(GAINS, constants[name][1])), name == jam) for name in PODS]
        self.chassis = Chassis(self.pods)
        self.headingKP = constants["heading"][1][0]
        self.kS = constants["kS"][1][0]
        self.session = f"{int(time.time() * 1000):x}"
        self.lock = threading.RLock()
        self.message, self.lastId = "", 0
        self.test = self.finished = None
        self.holdUntil, self.holdTarget = 0.0, 0.0
        self.heartbeat = 0.0
        self.sim_sec = self.next_frame = 0.0

    # ----- 3-1 主迴圈 -----

    def run(self):
        last = time.perf_counter()
        while True:
            time.sleep(max(0.0, last + LOOP_SEC - time.perf_counter()))
            now = time.perf_counter()
            with self.lock:
                self.advance(now - last)
                self.loop(now, now - last)
            last = now

    def advance(self, dt):
        """物理模型往前走 dt 秒，每步約 1 ms"""
        steps = max(1, round(dt / 0.001))
        for _ in range(steps):
            if self.sim_sec >= self.next_frame:
                self.next_frame = self.sim_sec + SERVO_FRAME_SEC
                for pod in self.pods:
                    pod.applied = pod.turnPower
            for pod in self.pods:
                pod.physics(dt / steps)
            self.chassis.physics(dt / steps)
            self.sim_sec += dt / steps
        for pod in self.pods:
            pod.sensed = wrap(pod.angle + random.gauss(0.0, ENCODER_NOISE_RAD))
        self.omegaSensed = self.chassis.omega + random.gauss(0.0, 0.01)

    def loop(self, now, dt):
        test = self.test
        if test is None:
            for pod in self.pods:
                pod.turn_only(self.holdTarget, dt) if now < self.holdUntil else pod.stop()
            return
        t, silent = now - test["start"], now - self.heartbeat
        if silent > (1.5 if test["moves"] else 2.0):
            self.finish(f"電腦斷線 {silent:.1f} 秒，已停止")
        elif t >= test["totalSec"]:
            self.finish(None)
        else:
            fault = test["step"](test, t, dt)
            test["voltsMin"] = min(test["voltsMin"], self.chassis.volts)
            test["progress"] = t / test["totalSec"]
            if fault:
                self.finish(fault)

    def launch(self, kind, moves, params, totalSec, step, columns, **extra):
        if self.test is not None:
            raise Busy("已經有測試在跑，等它跑完或先送 stop")
        if totalSec > 60:
            raise BadRequest("測試太長，最多 60 秒")
        self.lastId += 1
        self.holdUntil = 0.0
        self.heartbeat = time.perf_counter()
        self.test = {"id": self.lastId, "kind": kind, "moves": moves, "params": params, "totalSec": totalSec,
                     "step": step, "columns": columns, "rows": [], "progress": 0.0, "start": time.perf_counter(),
                     "gains": {p.name: dict(p.gains) for p in self.pods}, "headingKP": self.headingKP,
                     "voltsStart": self.chassis.volts, "voltsMin": self.chassis.volts, "extra": {}, **extra}
        return {"ok": True, "id": self.lastId, "totalSec": totalSec, "session": self.session}

    def finish(self, fault):
        for pod in self.pods:
            pod.stop()
        test, self.test = self.test, None
        self.message = fault or ""
        self.finished = {"ok": True, "id": test["id"], "kind": test["kind"], "session": self.session, "fault": fault,
                         "voltageStart": round(test["voltsStart"], 2), "voltageMin": round(test["voltsMin"], 2),
                         "voltageEnd": round(self.chassis.volts, 2), "headingKP": test["headingKP"],
                         "params": test["params"], "gains": test["gains"], **test["extra"],
                         "columns": test["columns"], "rows": [[round(v, 3) for v in row] for row in test["rows"]]}

    def pod_row(self, t, target):
        return ([t, math.degrees(target)] + [math.degrees(p.sensed) for p in self.pods]
                + [p.turnPower for p in self.pods])

    # ----- 3-2 轉向 PID -----

    def start_pid(self, params):
        ends, total = [], 0.0
        for deg, sec in params["steps"]:
            if not (abs(deg) <= 180 and 0.1 <= sec <= 5.0):
                raise BadRequest("steps：角度 ±180°、時間 0.1 ~ 5 秒")
            total += sec
            ends.append((total, math.radians(deg)))
        gains = self.parse_gains(params.get("gains", {}))
        started = self.launch("pid", False, params, total, self.step_pid, POD_COLUMNS, ends=ends,
                              anchors=[(p.sensed, 0.0) for p in self.pods])
        self.apply_gains(gains)
        self.test["gains"] = {p.name: dict(p.gains) for p in self.pods}
        return started

    def step_pid(self, test, t, dt):
        target = next(rad for end, rad in test["ends"] if t < end)
        for pod in self.pods:
            pod.turn_only(target, dt)
        test["rows"].append(self.pod_row(t, target))
        # 卡住保護：功率 ≥ 0.6 推 0.4 秒，角度變化不到 1.5°
        for i, pod in enumerate(self.pods):
            angle, since = test["anchors"][i]
            if abs(pod.turnPower) < 0.6 or abs(wrap(pod.sensed - angle)) > math.radians(1.5):
                test["anchors"][i] = (pod.sensed, t)
            elif t - since > 0.4:
                return f"{pod.name} 卡住：功率 {abs(pod.turnPower):.2f} 推了 0.4 秒都沒轉，檢查齒輪、伺服線、編碼器線"
        return None

    # ----- 3-3 斜坡 -----

    def start_ramp(self, params):
        sweep = bool(params.get("sweep", False))
        top = read_range(params, "maxPower", 0.2, 1.0 if sweep else 0.8, 1.0 if sweep else 0.8)
        rate = read_range(params, "powerPerSec", 0.03, 0.3, 0.15 if sweep else 0.08)
        return self.launch("ramp", False, params, 2 * top / rate + 0.5, self.step_ramp, POD_COLUMNS,
                           sweep=sweep, rate=rate, rampSec=top / rate, anchor=[0.0] * 4, quiet=[0.0] * 4,
                           extra={"startPower": {name: [None, None] for name in PODS}})

    def step_ramp(self, test, t, dt):
        half, gap = test["rampSec"], test["rampSec"] <= t < test["rampSec"] + 0.5
        direction = 0 if t < half else 1
        power = test["rate"] * (t if direction == 0 else t - half - 0.5)
        for i, pod in enumerate(self.pods):
            found = test["extra"]["startPower"][pod.name]
            if gap or t < 0.1:
                test["anchor"][i], test["quiet"][i] = pod.sensed, 0.0
            elif found[direction] is None:
                moved = abs(wrap(pod.sensed - test["anchor"][i]))
                if moved < math.radians(1.0):
                    test["quiet"][i] = abs(pod.turnPower)
                if moved > math.radians(3.0):
                    found[direction] = round(test["quiet"][i], 3)
            moving = found[direction] is not None
            rest = gap or (moving and not test["sweep"]) or (not moving and power > 0.8)
            pod.open_loop(0.0 if rest else power if direction == 0 else -power)
        test["rows"].append(self.pod_row(t, 0.0))
        return None

    # ----- 3-4 heading hold -----

    def start_heading(self, params):
        total, events = read_range(params, "settleSec", 0.0, 3.0, 0.6), []
        for event in params["events"]:
            step = event["type"] == "step"
            amount = (math.radians(read_range(event, "deltaDeg", -120, 120)) if step
                      else read_range(event, "stick", -1, 1))
            turn = 0.0 if step else read_range(event, "turnSec", 0.1, 2.0)
            events.append((total, step, amount, total + turn))
            total += turn + read_range(event, "holdSec", 0.3, 5.0)
        self.headingKP = read_range(params, "kP", 0.0, 10.0, self.headingKP)
        return self.launch("heading", True, params, total, self.step_heading,
                           ["tSec", "event", "headingDeg", "targetDeg", "holding", "omegaCmdDps", "omegaDps", "stick"],
                           events=events, current=-1, origin=self.chassis.heading, target=self.chassis.heading,
                           holding=True, releaseSec=0.0)

    def step_heading(self, test, t, dt):
        heading, omega_now, events = self.chassis.heading, self.omegaSensed, test["events"]
        while test["current"] < len(events) - 1 and t >= events[test["current"] + 1][0]:
            test["current"] += 1
            if events[test["current"]][1]:
                test["target"] += events[test["current"]][2]
        k = test["current"]
        stick = events[k][2] if k >= 0 and not events[k][1] and t < events[k][3] else 0.0

        # JoystickDrive.applyHeadingHold
        omega = stick * MAX_MPS / LEVER_M
        test["releaseSec"] += dt
        if stick:
            test.update(holding=False, target=heading, releaseSec=0.0)
        else:
            if not test["holding"]:
                test["target"] = heading
                test["holding"] = abs(omega_now) < ENGAGE or test["releaseSec"] >= MAX_WAIT_SEC
            error = wrap(test["target"] - heading)
            omega = (0.0 if not test["holding"] or abs(error) < HOLD_TOLERANCE_RAD
                     else clamp(self.headingKP * error, -MAX_OMEGA, MAX_OMEGA))
        # JoystickDrive.limitTurnReversal
        if omega * omega_now < 0:
            omega = sign(omega) * min(abs(omega), max(0.0, 8.0 - abs(omega_now)))

        self.spin(omega, dt)
        test["rows"].append([t, k, math.degrees(heading - test["origin"]), math.degrees(test["target"] - test["origin"]),
                             1.0 if test["holding"] else 0.0, math.degrees(omega), math.degrees(omega_now), stick])
        return None

    def spin(self, omega, dt):
        """SwerveSubsystem.drive(0, 0, omega)：四顆輪子轉到切線方向；沒對準時一起降速"""
        speed = abs(omega) * LEVER_M
        if speed < 0.008:
            for pod in self.pods:
                pod.stop()
            return
        angles = [math.atan2(omega * WHEEL_XY[p.name][0], -omega * WHEEL_XY[p.name][1]) for p in self.pods]
        scale = math.sqrt(sum(abs(math.cos(a - p.sensed)) for a, p in zip(angles, self.pods)) / 4)
        for angle, pod in zip(angles, self.pods):
            pod.set_desired(angle, (self.kS + speed / MAX_MPS) * scale, dt)
            ground = self.chassis.wheel_speed(pod) / max(1.0, self.chassis.volts / 12.0)   # 滿電時本來就比較快
            power = pod.drivePower
            if power * ground > 0 and abs(ground) > speed + 0.10:
                pod.drivePower = 0.0      # SwerveModule 收油煞車

    # ----- 3-5 直走 -----

    def start_drive(self, params):
        power = read_range(params, "power", -1, 1)
        sec = read_range(params, "sec", 0.2, 2.0, 1.0)
        then = sign(power) * read_range(params, "thenPower", 0, 1, 0.0)
        return self.launch("drive", True, params, 0.6 + sec + read_range(params, "thenSec", 0, 1, 0.6), self.step_drive,
                           ["tSec", "phase", "power", "speedMps", "forwardM", "leftM", "headingDeg", "volts"],
                           powers=[0.0, power, then], switch=0.6 + sec, origin=self.chassis.forward,
                           heading=self.chassis.heading, nextRow=0.0, phase=0)

    def step_drive(self, test, t, dt):
        phase = 0 if t < 0.6 else 1 if t < test["switch"] else 2
        distance = self.chassis.forward - test["origin"]
        if abs(distance) > 2.0:
            return "走滿 2.0 m，提早停止"
        if phase != test["phase"]:
            test["nextRow"] = t
            for pod in self.pods:
                if phase == 1 and abs(wrap(pod.target - pod.sensed)) > math.radians(5.0):
                    return pod.name + " 沒有轉到正前方，先把轉向調好再測直走"
        test["phase"] = phase
        for pod in self.pods:
            pod.set_desired(0.0, test["powers"][phase], dt)
        if t >= test["nextRow"]:
            test["nextRow"] += 0.04
            test["rows"].append([t, phase, test["powers"][phase], self.chassis.speed + random.gauss(0.0, 0.01), distance, 0.0,
                                 math.degrees(self.chassis.heading - test["heading"]), self.chassis.volts])
        return None

    # ----- 3-6 其他命令 -----

    def parse_gains(self, data):
        return {name: {k: read_range(data[name], k, 0.0, MAX_GAIN[k]) for k in GAINS} for name in PODS if name in data}

    def apply_gains(self, gains):
        for pod in self.pods:
            if pod.name in gains:
                pod.gains = gains[pod.name]
                pod.controller.reset()

    def state(self):
        test = self.test
        mode = test["kind"].upper() if test else "HOLD" if time.perf_counter() < self.holdUntil else "IDLE"
        return {"ok": True, "mock": True, "robot": "oneShooter", "opmode": OPMODE, "session": self.session, "mode": mode, "started": True,
                "message": self.message, "runningId": test["id"] if test else 0,
                "progress": test["progress"] if test else 0.0, "loopHz": 1 / LOOP_SEC,
                "voltage": round(self.chassis.volts, 2), "pinpoint": "READY",
                "headingDeg": round(math.degrees(wrap(self.chassis.heading)), 2), "headingKP": self.headingKP,
                "targetDeg": 0.0,
                "pods": [{"name": p.name, "angleDeg": round(math.degrees(p.sensed), 2),
                          "power": round(p.turnPower, 3), **p.gains} for p in self.pods]}

    def handle(self, method, path, query, data):
        """回傳 (狀態碼, JSON)"""
        if path == "/api/state":
            return 200, self.state()
        if path == "/api/stop":
            if self.test:
                self.finish("收到 STOP")
            self.holdUntil = 0.0
            return 200, {"ok": True}
        if path == "/api/status":
            asked = int(query["id"][0])
            if self.test and asked == self.test["id"]:
                self.heartbeat = time.perf_counter()
                return 200, {"ok": True, "done": False, "progress": self.test["progress"], "session": self.session}
            if self.finished and asked == self.finished["id"]:
                return 200, {"ok": True, "done": True, "session": self.session}
        if path == "/api/result" and self.finished and int(query["id"][0]) == self.finished["id"]:
            return 200, self.finished
        if method == "POST":
            start = {"/api/trial": self.start_pid, "/api/ramp": self.start_ramp,
                     "/api/heading": self.start_heading, "/api/drive": self.start_drive}.get(path)
            if start:
                return 200, start(data)
            if path in ("/api/gains", "/api/hold") and self.test:
                raise Busy("測試進行中")
            if path == "/api/gains":
                self.apply_gains(self.parse_gains(data))
                return 200, {"ok": True}
            if path == "/api/hold":
                self.holdTarget = math.radians(read_range(data, "targetDeg", -180, 180))
                self.holdUntil = time.perf_counter() + 10.0
                return 200, {"ok": True}
        return 404, {"ok": False, "error": "沒有這個網址或測試：" + path}


# =====================================================================
# 4. 網路服務
# =====================================================================

class Handler(BaseHTTPRequestHandler):
    robot = None

    def log_message(self, *args):
        pass

    def respond(self, method):
        url = urlparse(self.path)
        raw = self.rfile.read(int(self.headers.get("Content-Length") or 0))
        try:
            data = json.loads(raw) if raw else {}
            with self.robot.lock:
                status, answer = self.robot.handle(method, url.path, parse_qs(url.query), data)
        except Busy as e:
            status, answer = 409, {"ok": False, "error": str(e)}
        except (BadRequest, KeyError, ValueError, TypeError) as e:
            status, answer = 400, {"ok": False, "error": f"內容有錯：{e}"}
        body = json.dumps(answer, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        self.respond("GET")

    def do_POST(self):
        self.respond("POST")


# =====================================================================
# 5. 進入點
# =====================================================================

def main():
    sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description="模擬機器（練習調參流程用）")
    parser.add_argument("--port", type=int, default=8199)
    parser.add_argument("--jam", choices=PODS, help="讓這一顆轉向卡死，測試保護功能")
    args = parser.parse_args()
    Handler.robot = Robot(args.jam)
    threading.Thread(target=Handler.robot.run, daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print(f"模擬機器 http://127.0.0.1:{args.port}（Ctrl+C 結束）", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
