"""
Heading hold（TeleOp 放開旋轉搖桿後鎖車頭）測試：產生事件、分析、評分、建議值

    搭配 PidfLiveTuner 的 POST /api/heading/trial。角度一律 deg，時間 s。
    kP 單位 (rad/s) / rad（跟 OIConstants.kHeadingHoldP 相同）。

    兩種事件：
        step     鎖住的目標直接改 deltaDeg（等同被撞歪）→ 評 P 拉回來的過程
        release  假搖桿推一段後放開 → 評放開後的鎖定（超調、擺動），並估計 DelaySec 建議值

    只有 kP 會被搜尋；ToleranceDeg、DelaySec 只依量測給建議值，MaxOmega 固定。

分區：
    1. 產生事件
    2. 分析：step 事件
    3. 分析：release 事件
    4. 整次測試的分數與建議值
    5. 規則建議（kP）
    6. 工具
"""

import math

from tuner_core import analyze_step

STILL_DPS = 8.0          # 單位 deg/s：角速度低於這個值視為「停住了」
VEL_WINDOW_SEC = 0.06    # 單位 s：估計角速度用的時間窗
TOGGLE_HZ_HIGH = 2.0     # 單位 Hz：停住時修正輸出開 / 關切換超過這個頻率 → 容許誤差太小
TOGGLE_HZ_LOW = 0.3      # 單位 Hz：幾乎不切換 → 容許誤差可以試著縮小


# =====================================================================
# 1. 產生事件
# =====================================================================

def make_events(h, rng):
    """
    每個步階大小各一次（順序打亂），方向正負交替 → 車頭不會一直往同一邊累積
    release 事件隨機插入，搖桿方向也正負交替
    """
    mags = [float(a) for a in h["stepsDeg"]]
    rng.shuffle(mags)
    sign = rng.choice((-1.0, 1.0))
    events = []
    for m in mags:
        events.append({"type": "step", "deltaDeg": round(sign * m, 2), "holdSec": float(h["holdSec"])})
        sign = -sign

    stick_sign = rng.choice((-1.0, 1.0))
    for _ in range(int(h["releases"])):
        ev = {"type": "release", "stick": round(stick_sign * float(h["releaseStick"]), 3),
              "turnSec": float(h["releaseTurnSec"]), "holdSec": float(h["releaseHoldSec"])}
        events.insert(rng.randint(0, len(events)), ev)
        stick_sign = -stick_sign
    return events


# =====================================================================
# 2. 分析：step 事件
# =====================================================================

def _rows_of(result, k):
    cols = result["columns"]
    ie = cols.index("event")
    return [r for r in result["rows"] if int(round(r[ie])) == k]


def analyze_step_event(result, k, prev_target, h, max_omega_dps, tol_deg):
    """回傳 analyze_step 的指標，再加上停住時修正輸出開 / 關的切換頻率（toggleHz）"""
    cols = result["columns"]
    it, ih, itg, iw = (cols.index(c) for c in ("tSec", "headingDeg", "targetDeg", "omegaDegPerSec"))
    ev = result["events"][k]
    rows = _rows_of(result, k)
    if len(rows) < 5:
        return None
    t0 = ev["startSec"]
    times = [r[it] - t0 for r in rows]
    target = rows[-1][itg]
    # * 旋轉輸出 / 上限 當作「功率」：飽和比例、抖動頻率才跟 PIDF 的定義一樣
    powers = [r[iw] / max_omega_dps for r in rows]
    seg = analyze_step(times, [r[ih] for r in rows], powers, prev_target, target,
                       float(ev["holdSec"]), float(h["settleBandDeg"]), h["weights"])

    # 2-1 最後 30%：修正輸出在 0 和非 0 之間切換的頻率，以及 |誤差| 的 90 百分位
    tail = [r for r, t in zip(rows, times) if t >= float(ev["holdSec"]) * 0.7]
    toggles = sum(1 for a, b in zip(tail, tail[1:]) if (a[iw] == 0) != (b[iw] == 0))
    dur = (tail[-1][it] - tail[0][it]) if len(tail) > 1 else 0
    seg["toggleHz"] = toggles / dur if dur > 0 else 0.0
    errs = sorted(abs(r[itg] - r[ih]) for r in tail)
    seg["tailP90Deg"] = errs[int(0.9 * (len(errs) - 1))] if errs else None
    seg["type"] = "step"
    return seg


# =====================================================================
# 3. 分析：release 事件
# =====================================================================

def analyze_release_event(result, k, h):
    """
    放開後：
        lagSec        放開搖桿 → 開始鎖定的時間
        coastDeg      放開時的車頭 → 開始鎖定時的車頭（慣性多轉的角度）
        lockVelDps    開始鎖定那一刻的角速度（大 = DelaySec 太短，鎖的時候車還在轉）
        driftDeg      鎖定後離目標最遠多少
        settleSec     鎖定後多久穩定在 ±band 內
        oscCount      鎖定後誤差正負號變化次數
        suggestDelay  limiter 歸零 → 車真的停住（< STILL_DPS）的時間 = 建議的 DelaySec
    """
    cols = result["columns"]
    it, ih, itg, ihd, iw = (cols.index(c) for c in ("tSec", "headingDeg", "targetDeg", "holding", "omegaDegPerSec"))
    ev = result["events"][k]
    rows = _rows_of(result, k)
    if len(rows) < 5:
        return None
    w = h["weights"]
    band = float(h["settleBandDeg"])
    hold = float(ev["holdSec"])
    t_rel = ev["startSec"] + float(ev["turnSec"])
    after = [r for r in rows if r[it] >= t_rel]
    if len(after) < 3:
        return None
    times = [r[it] for r in rows]
    vel = _velocity(times, [r[ih] for r in rows])
    vel_of = dict(zip(times, vel))

    # 3-1 limiter 歸零（旋轉輸出 = 0 且還沒鎖；DelaySec = 0 時就是鎖定那一刻）、鎖定時間
    t_zero = next((r[it] for r in after if (r[iw] == 0 and r[ihd] == 0) or r[ihd] == 1), None)
    lock = next((r for r in after if r[ihd] == 1), None)
    out = {"type": "release", "stick": ev["stick"]}
    if lock is None:
        out.update(lagSec=None, coastDeg=None, lockVelDps=None, driftDeg=None, settleSec=None,
                   oscCount=0, suggestDelay=None,
                   cost=w["settleSec"] * hold + w["unsettled"])
        return out

    # 3-2 放開後的慣性、鎖定時的角速度
    out["lagSec"] = lock[it] - t_rel
    out["coastDeg"] = abs(lock[ih] - after[0][ih])
    out["lockVelDps"] = abs(vel_of[lock[it]])

    # 3-3 鎖定後的誤差
    locked = [r for r in after if r[it] >= lock[it]]
    errors = [r[itg] - r[ih] for r in locked]
    out["driftDeg"] = max(abs(e) for e in errors)
    settle = 0.0
    for i in range(len(locked) - 1, -1, -1):
        if abs(errors[i]) > band:
            settle = (locked[i + 1][it] - lock[it]) if i + 1 < len(locked) else None
            break
    out["settleSec"] = settle
    osc, last = 0, 0
    for e in errors:
        s = 0 if abs(e) < 0.5 else (1 if e > 0 else -1)
        if s:
            osc += (last != 0 and s != last)
            last = s
    out["oscCount"] = osc

    # 3-4 建議的 DelaySec：limiter 歸零後，車子多久才真的停住
    if t_zero is not None:
        t_still = next((t for t in times if t >= t_zero and abs(vel_of[t]) < STILL_DPS), None)
        out["suggestDelay"] = None if t_still is None else min(0.5, max(0.0, t_still - t_zero + 0.03))
    else:
        out["suggestDelay"] = None

    remain = hold - out["lagSec"]
    out["cost"] = (w["settleSec"] * (settle if settle is not None else remain)
                   + w["driftDeg"] * out["driftDeg"] + w["oscCount"] * osc
                   + w["unsettled"] * (1 if settle is None else 0))
    return out


# =====================================================================
# 4. 整次測試的分數與建議值
# =====================================================================

def analyze_heading_trial(result, cfg):
    h = cfg["heading"]
    gains = result["gains"]
    max_omega = float(gains["maxOmegaDegPerSec"])
    tol = float(gains["toleranceDeg"])
    cols = result["columns"]
    itg = cols.index("targetDeg")

    steps, releases = [], []
    prev_target = result["rows"][0][itg] if result["rows"] else 0.0
    for k, ev in enumerate(result["events"]):
        rows = _rows_of(result, k)
        if ev["type"] == "step":
            # 上一個目標 = 這個事件的目標 − delta（不受前一個 release 鎖在哪裡影響）
            if rows:
                prev_target = rows[-1][itg] - float(ev["deltaDeg"])
            seg = analyze_step_event(result, k, prev_target, h, max_omega, tol)
            if seg:
                steps.append(seg)
        else:
            seg = analyze_release_event(result, k, h)
            if seg:
                releases.append(seg)

    fault = result.get("fault")
    step_cost = _mean([s["cost"] for s in steps])
    release_cost = _mean([s["cost"] for s in releases])
    cost = None
    if step_cost is not None:
        cost = step_cost + float(h["releaseWeight"]) * (release_cost or 0.0)
    if fault:
        cost = 10.0   # ! 失控 / 編碼器故障：給很差的分數，讓搜尋離開這附近

    summary = {
        "kP": gains["kP"], "gains": gains, "fault": fault,
        "cost": None if cost is None else round(cost, 4),
        "stepCost": step_cost, "releaseCost": release_cost,
        "overshootPct": _max([s["overshootPct"] for s in steps]),
        "settleSec": _mean([s["settleSec"] if s["settleSec"] is not None else float(h["holdSec"])
                            for s in steps]),
        "sseDeg": _mean([s["sseDeg"] for s in steps]),
        "oscCount": _mean([s["oscCount"] for s in steps]),
        "satFrac": _mean([s["satFrac"] for s in steps]),
        "unsettledCount": sum(1 for s in steps + releases if s.get("settleSec") is None),
        "toggleHz": _mean([s["toggleHz"] for s in steps]),
        "tailP90Deg": _max([s["tailP90Deg"] for s in steps]),
        "releaseDriftDeg": _max([s["driftDeg"] for s in releases]),
        "releaseOscCount": _mean([s["oscCount"] for s in releases]),
        "lockVelDps": _max([s["lockVelDps"] for s in releases]),
        "coastDeg": _mean([s["coastDeg"] for s in releases]),
        "steps": steps, "releases": releases,
    }
    summary["suggest"] = suggest_other(summary, tol, float(gains["delaySec"]))
    summary["issues"] = issues_of(summary, h)
    return summary


def suggest_other(s, tol_deg, delay_sec):
    """ToleranceDeg / DelaySec 的建議值（只給建議，不會自動寫入）"""
    out = {}

    # 4-1 容許誤差：停住時修正輸出一直開開關關 → 放大；幾乎不切換且誤差遠小於容許值 → 試著縮小
    toggle = s["toggleHz"]
    if toggle is not None:
        if toggle > TOGGLE_HZ_HIGH:
            out["toleranceDeg"] = (round(min(4.0, tol_deg * 1.3), 2), f"停住時修正開關切換 {toggle:.1f} Hz → 放大")
        elif toggle < TOGGLE_HZ_LOW and tol_deg > 0.75 and (s["tailP90Deg"] or 0) < 0.6 * tol_deg:
            out["toleranceDeg"] = (round(max(0.5, tol_deg * 0.8), 2), "停住時幾乎不切換 → 可試著縮小")
        else:
            out["toleranceDeg"] = (round(tol_deg, 2), "維持")

    # 4-2 延遲：放開後車子真的停住所需的時間（取各次 release 的中位數）
    delays = sorted(r["suggestDelay"] for r in s["releases"] if r.get("suggestDelay") is not None)
    if delays:
        d = delays[len(delays) // 2]
        why = "鎖定時車還在轉" if (s["lockVelDps"] or 0) > STILL_DPS * 2 else "依停住時間"
        out["delaySec"] = (round(d, 3), why)
    else:
        out["delaySec"] = (round(delay_sec, 3), "沒有 release 資料，維持")
    return out


def issues_of(s, h):
    out = []
    if s["fault"]:
        out.append("測試中止：" + str(s["fault"]))
    if s["unsettledCount"]:
        out.append(f"{s['unsettledCount']} 次沒到位（±{float(h['settleBandDeg']):g}°）")
    if (s["overshootPct"] or 0) > 10:
        out.append(f"步階過衝 {s['overshootPct']:.0f}%")
    if (s["oscCount"] or 0) >= 2:
        out.append(f"步階擺動 {s['oscCount']:.1f} 次")
    if (s["releaseDriftDeg"] or 0) > 5:
        out.append(f"放開後偏 {s['releaseDriftDeg']:.1f}°")
    if (s["lockVelDps"] or 0) > STILL_DPS * 2:
        out.append(f"鎖定時還在轉 {s['lockVelDps']:.0f}°/s")
    if (s["toggleHz"] or 0) > TOGGLE_HZ_HIGH:
        out.append(f"停住時修正開關 {s['toggleHz']:.1f} Hz")
    return out or ["良好"]


# =====================================================================
# 5. 規則建議（kP）
# =====================================================================

def suggest_kp(s, kp, bounds):
    """過衝 / 擺動 → 降 P；慢且沒飽和 → 加 P。沒建議回傳 None"""
    if s is None:
        return None
    if (s["overshootPct"] or 0) > 10 or (s["oscCount"] or 0) >= 2 or (s["releaseOscCount"] or 0) >= 2:
        new, why = kp * 0.8, "過衝/擺動 → 降 P"
    elif (s["settleSec"] or 0) > 0.6 and (s["satFrac"] or 0) < 0.5:
        new, why = kp * 1.3, "慢 → 加 P"
    else:
        return None
    return clip_kp(new, bounds), why


# =====================================================================
# 6. 工具
# =====================================================================

def clip_kp(kp, bounds):
    lo, hi = (float(x) for x in bounds)
    return round(min(max(float(kp), lo), hi), 4)


def _velocity(times, angles):
    """以 ±VEL_WINDOW_SEC/2 的時間窗估計角速度（deg/s）"""
    n = len(times)
    out = [0.0] * n
    j0 = j1 = 0
    for i in range(n):
        while times[j0] < times[i] - VEL_WINDOW_SEC / 2:
            j0 += 1
        while j1 + 1 < n and times[j1 + 1] <= times[i] + VEL_WINDOW_SEC / 2:
            j1 += 1
        dt = times[j1] - times[j0]
        out[i] = (angles[j1] - angles[j0]) / dt if dt > 1e-6 else 0.0
    return out


def _mean(xs):
    xs = [x for x in xs if x is not None]
    return sum(xs) / len(xs) if xs else None


def _max(xs):
    xs = [x for x in xs if x is not None]
    return max(xs) if xs else None
