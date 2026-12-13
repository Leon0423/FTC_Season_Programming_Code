"""
PIDF 調參共用核心：機器 API、隨機測試角度、步階分析、評分、規則建議

    角度一律 deg，時間 s。
    增益：P = power/rad、I = power/(rad·s)、D = power/(rad/s)、F = power。

分區：
    1. 常數與預設設定
    2. 設定檔（合併 / 檢查）
    3. 機器 API
    4. 隨機測試角度
    5. 分析：單一步階
    6. 分析：整次測試與評分
    7. 規則建議
    7-1 分階段調參：起動功率、繼電器、公式
    8. 檔案工具
"""

import copy
import json
import math
import os
import time
import urllib.error
import urllib.request

# =====================================================================
# 1. 常數與預設設定
# =====================================================================

PODS = ["FL", "FR", "BL", "BR"]
PARAMS = ["kP", "kI", "kD", "kF"]

# 1-1 步階大小分組：(名稱, 下限（不含）, 上限（含）)，單位 deg
#     每輪每組都會抽到，總分 = 各組平均分數再平均 → 隨機角度下分數仍可互相比較
BUCKETS = [("small", 0, 20), ("medium", 20, 60), ("large", 60, 110), ("xlarge", 110, 180)]
BUCKET_LABELS = {"small": "小 ≤20°", "medium": "中 20~60°", "large": "大 60~110°", "xlarge": "特大 >110°"}

DEFAULT_CONFIG = {
    "version": 1,
    "rounds": 500,
    "trial": {
        "angleSetDeg": [5, 10, 15, 20, 30, 45, 60, 90, 120, 135, 150, 170],  # 步階大小候選，單位 deg
        "stepsPerTrial": 12,
        "holdSec": 0.9,      # 每個步階維持時間
        "settleSec": 0.8,    # 測試開始前先回到 0° 的時間（不計分）
    },
    "tune": {
        "params": {"kP": True, "kI": False, "kD": True, "kF": True},   # 要自動調的參數
        # * 範圍照實機手調結果訂（P 約 0.2、D 0.01~0.02、F 約 0.5），上限留 10 倍左右的空間
        "bounds": {"kP": [0.02, 3.0], "kI": [0.0, 1.0], "kD": [0.0, 0.2], "kF": [0.0, 0.8]},
        "initialSigma": 0.35,      # 擾動步長（對數空間）
        "retestEvery": 5,          # 每幾輪重測一次目前最佳
        "acceptMarginPct": 3.0,    # 新組合要比目前最佳好這麼多 % 才接受
        "ruleProbability": 0.5,    # 探索時採用規則建議的機率
        # 收斂判定：每顆沒鎖定的 pod 步長 σ 都 ≤ convergeSigma，且至少跑了 convergeMinRounds 輪
        # * 收斂（或輪數用完）後 PIDF 階段就停止；heading hold 要使用者另外按開始
        "convergeSigma": 0.08,
        "convergeMinRounds": 60,
    },
    # 分階段調參（method = "staged"）：F 起動功率 → 繼電器量 Ku、Tu → 公式算 P、D → 小範圍微調
    # method = "search" 則跳過前三段，直接用上面的隨機搜尋
    "staged": {
        "method": "staged",
        "rampRatePerSec": 0.08,   # 斜坡：功率每秒加多少
        "rampMaxPower": 0.7,      # 斜坡：最大功率（到這裡還不動就當作量不到）；實機起動約 0.5，要留空間
        "rampMoveDeg": 1.5,       # 斜坡：轉超過幾度算「開始動」，單位 deg（太大會量偏高：轉得慢時要等一段才達到）
        "kFScale": 1.0,           # kF = 起動功率（正反平均）× 這個比例
        # ! 起動功率很高的伺服（實機約 0.5）kF 不能打折：低於靜摩擦時小誤差推不動，P 小的公式會全部失準
        "relayAmplitude": 0.12,   # 繼電器：在 kF 之外再加的功率 d
        "relayHysteresisDeg": 1.5,  # 繼電器：切換的遲滯，單位 deg
        "relaySec": 3.0,          # 繼電器：振盪多久
        "rule": "zn_no_overshoot",   # 公式（見 7-1 TUNING_RULES）；照實機擬合的模擬：不過衝 ≈ 少量過衝 > 經典 ≈ PD
        "fineSigma": 0.15,        # 微調：擾動起始步長（比 initialSigma 小）
    },
    # Heading hold（TeleOp 放開旋轉搖桿後鎖車頭）的 P 自動調參，獨立的階段（儀表板 ② 按開始才跑）
    # ! 驅動馬達會出力、整台車原地轉：車子要放在地上
    "heading": {
        "rounds": 40,
        "kPBounds": [0.5, 10.0],       # 單位 (rad/s) / rad
        "initialSigma": 0.35,
        "retestEvery": 4,
        "acceptMarginPct": 3.0,
        "ruleProbability": 0.4,
        "settleSec": 0.8,              # 開始前先鎖住目前方向的時間（不計分）
        "stepsDeg": [10, 20, 30, 45, 60, 90],   # A：目標步階大小，每輪每個各一次，方向正負交替
        "holdSec": 1.6,                # A：每個步階觀察多久
        "releases": 2,                 # B：每輪幾次「假搖桿轉一段後放開」
        "releaseStick": 0.6,           # B：搖桿推多少 (0.1 ~ 1)
        "releaseTurnSec": 0.6,         # B：推多久
        "releaseHoldSec": 1.8,         # B：放開後觀察多久
        "releaseWeight": 0.5,          # 總分 = 步階平均分數 + releaseWeight × 放開平均分數
        "settleBandDeg": 2.0,          # 到位範圍
        "weights": {
            "settleSec": 1.0, "overshootPct": 0.01, "sseDeg": 0.15,
            "oscCount": 0.05, "chatterHz": 0.01, "unsettled": 0.5, "driftDeg": 0.05,
        },
    },
    "pods": {p: {"lock": False} for p in PODS},
    "weights": {   # 每個步階的分數 = Σ 權重 × 指標
        "settleSec": 1.0, "overshootPct": 0.01, "sseDeg": 0.15,
        "oscCount": 0.05, "chatterHz": 0.01, "unsettled": 0.5,
    },
    "safety": {"minVoltage": 11.5},
    "analysis": {"settleBandDeg": 2.0},
}


# =====================================================================
# 2. 設定檔
# =====================================================================

def merge_config(user):
    """把使用者設定蓋在預設值上（缺的欄位補預設）"""
    def merge(base, over):
        out = copy.deepcopy(base)
        for k, v in (over or {}).items():
            out[k] = merge(out[k], v) if isinstance(out.get(k), dict) and isinstance(v, dict) else v
        return out
    return merge(DEFAULT_CONFIG, user)


def validate_config(cfg):
    """檢查範圍，錯了丟 ValueError（訊息給儀表板顯示）"""
    def need(cond, msg):
        if not cond:
            raise ValueError(msg)

    t = cfg["trial"]
    need(1 <= int(cfg["rounds"]) <= 5000, "輪數要在 1 ~ 5000")
    angles = [float(a) for a in t["angleSetDeg"]]
    need(angles and all(0 < a <= 175 for a in angles), "角度清單每個值要在 0 ~ 175°")
    need(4 <= int(t["stepsPerTrial"]) <= 40, "每輪步數要在 4 ~ 40")
    need(0.3 <= float(t["holdSec"]) <= 3.0, "每步時間要在 0.3 ~ 3 秒")
    need(0.0 <= float(t["settleSec"]) <= 3.0, "準備時間要在 0 ~ 3 秒")
    need(float(t["settleSec"]) + int(t["stepsPerTrial"]) * float(t["holdSec"]) <= 55, "單輪總時間不能超過 55 秒")

    tune = cfg["tune"]
    for p in PARAMS:
        lo, hi = (float(x) for x in tune["bounds"][p])
        need(0 <= lo <= hi, f"{p} 範圍要 0 ≤ 下限 ≤ 上限")
        need(hi <= (1.0 if p == "kF" else 20.0), f"{p} 上限太大")
    need(0.01 <= float(tune["initialSigma"]) <= 1.5, "起始步長要在 0.01 ~ 1.5")
    need(2 <= int(tune["retestEvery"]) <= 50, "重測間隔要在 2 ~ 50")
    need(0 <= float(tune["acceptMarginPct"]) <= 50, "接受門檻要在 0 ~ 50%")
    need(0 <= float(tune["ruleProbability"]) <= 1, "規則機率要在 0 ~ 1")
    need(all(float(v) >= 0 for v in cfg["weights"].values()), "權重不能是負的")
    need(0 <= float(cfg["safety"]["minVoltage"]) <= 14, "最低電壓要在 0 ~ 14 V")
    sg = cfg["staged"]
    need(sg["method"] in ("staged", "search"), "調參方式要是 staged 或 search")
    need(sg["rule"] in TUNING_RULES, "公式要是 " + " / ".join(TUNING_RULES))
    need(0.01 <= float(sg["rampRatePerSec"]) <= 0.5, "斜坡速度要在 0.01 ~ 0.5 /s")
    need(0.05 <= float(sg["rampMaxPower"]) <= 0.8, "斜坡最大功率要在 0.05 ~ 0.8")
    need(0.02 <= float(sg["relayAmplitude"]) <= 0.5, "繼電器功率要在 0.02 ~ 0.5")
    need(1.0 <= float(sg["relaySec"]) <= 10.0, "繼電器時間要在 1 ~ 10 s")
    need(0.5 <= float(cfg["analysis"]["settleBandDeg"]) <= 10, "到位範圍要在 0.5 ~ 10°")
    need(0.01 <= float(tune["convergeSigma"]) <= 1.0, "收斂步長要在 0.01 ~ 1")
    need(0 <= int(tune["convergeMinRounds"]) <= 5000, "收斂最少輪數要在 0 ~ 5000")

    h = cfg["heading"]
    lo, hi = (float(x) for x in h["kPBounds"])
    need(0 < lo <= hi <= 20, "heading kP 範圍要 0 < 下限 ≤ 上限 ≤ 20")
    need(1 <= int(h["rounds"]) <= 1000, "heading 輪數要在 1 ~ 1000")
    need(0.01 <= float(h["initialSigma"]) <= 1.5, "heading 起始步長要在 0.01 ~ 1.5")
    need(2 <= int(h["retestEvery"]) <= 50, "heading 重測間隔要在 2 ~ 50")
    need(0 <= float(h["acceptMarginPct"]) <= 50, "heading 接受門檻要在 0 ~ 50%")
    need(0 <= float(h["ruleProbability"]) <= 1, "heading 規則機率要在 0 ~ 1")
    steps = [float(a) for a in h["stepsDeg"]]
    need(steps and all(1 <= a <= 120 for a in steps), "heading 步階每個值要在 1 ~ 120°")
    need(0.3 <= float(h["holdSec"]) <= 5, "heading 每步時間要在 0.3 ~ 5 秒")
    need(0 <= int(h["releases"]) <= 10, "heading 放開次數要在 0 ~ 10")
    need(0.1 <= float(h["releaseStick"]) <= 1, "heading 搖桿量要在 0.1 ~ 1")
    need(0.1 <= float(h["releaseTurnSec"]) <= 3, "heading 推搖桿時間要在 0.1 ~ 3 秒")
    need(0.3 <= float(h["releaseHoldSec"]) <= 5, "heading 放開後觀察時間要在 0.3 ~ 5 秒")
    need(0 <= float(h["settleSec"]) <= 5, "heading 準備時間要在 0 ~ 5 秒")
    need(float(h["releaseWeight"]) >= 0, "heading 放開權重不能是負的")
    need(0.5 <= float(h["settleBandDeg"]) <= 10, "heading 到位範圍要在 0.5 ~ 10°")
    need(all(float(v) >= 0 for v in h["weights"].values()), "heading 權重不能是負的")
    total = (float(h["settleSec"]) + len(steps) * float(h["holdSec"])
             + int(h["releases"]) * (float(h["releaseTurnSec"]) + float(h["releaseHoldSec"])))
    need(total <= 55, f"heading 單輪總時間 {total:.0f} 秒，不能超過 55 秒")
    return cfg


# =====================================================================
# 3. 機器 API
# =====================================================================

class RobotError(Exception):
    pass


class TrialAborted(Exception):
    pass


def http_json(url, body=None, timeout=3.0):
    """GET（body=None）或 POST JSON；HTTP 錯誤也回傳機器給的 JSON，連不上丟 RobotError"""
    data = None if body is None else json.dumps(body).encode("utf-8")
    req = urllib.request.Request(url, data=data, method="GET" if body is None else "POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        try:
            return json.loads(e.read().decode("utf-8"))
        except Exception:
            return {"ok": False, "error": f"HTTP {e.code}"}
    except Exception as e:
        raise RobotError(f"連不上 {url}：{e}")


class Robot:
    def __init__(self, base):
        self.base = base.rstrip("/")

    def state(self):
        return http_json(self.base + "/api/state")

    def set_gains(self, gains_by_pod):
        resp = http_json(self.base + "/api/gains", gains_by_pod)
        if not resp.get("ok"):
            raise RobotError("設定增益失敗：" + str(resp.get("error")))

    def stop(self):
        return http_json(self.base + "/api/stop", {})

    def run_trial(self, steps_deg, hold_sec, settle_sec, start_deg=0.0,
                  on_progress=None, should_abort=None):
        """開始測試並等到完成，回傳完整取樣資料"""
        resp = http_json(self.base + "/api/trial", {
            "stepsDeg": steps_deg, "holdSec": hold_sec, "settleSec": settle_sec, "startDeg": start_deg})
        return self._wait_result(resp, on_progress, should_abort)

    def set_heading_gains(self, gains):
        """改 heading hold 調參值（kP / maxOmegaDegPerSec / toleranceDeg / delaySec，沒給的不改）"""
        resp = http_json(self.base + "/api/heading/gains", gains)
        if not resp.get("ok"):
            raise RobotError("設定 heading hold 失敗：" + str(resp.get("error")))

    def run_podtest(self, body, on_progress=None, should_abort=None):
        """開迴路測試（type = ramp / relay，格式見 PidfLiveTuner 檔頭），等到完成回傳結果"""
        resp = http_json(self.base + "/api/podtest", body)
        return self._wait_result(resp, on_progress, should_abort)

    def run_heading_trial(self, events, settle_sec, on_progress=None, should_abort=None):
        """開始 heading hold 測試並等到完成（事件格式見 PidfLiveTuner 檔頭）"""
        resp = http_json(self.base + "/api/heading/trial", {"events": events, "settleSec": settle_sec})
        return self._wait_result(resp, on_progress, should_abort)

    def _wait_result(self, resp, on_progress, should_abort):
        """等機器跑完測試，回傳結果"""
        if not resp.get("ok"):
            raise RobotError("機器拒絕開始測試：" + str(resp.get("error")))
        trial_id, total = resp["trialId"], resp.get("totalSec", 0)

        deadline = time.time() + total + 8.0
        time.sleep(min(total, 0.3))
        while time.time() < deadline:
            if should_abort and should_abort():
                self.stop()
                raise TrialAborted()
            result = http_json(f"{self.base}/api/trial/result?id={trial_id}", timeout=10.0)
            if result.get("ok") and result.get("done"):
                return result
            if not result.get("ok"):
                raise RobotError("測試失敗：" + str(result.get("error")))
            if on_progress:
                on_progress(result.get("progress", 0.0))
            time.sleep(0.25)
        raise RobotError("等待測試結果逾時")


# =====================================================================
# 4. 隨機測試角度
# =====================================================================

def wrap_deg(a):
    """把角度包到 -180 ~ 180"""
    return (a + 180.0) % 360.0 - 180.0


def bucket_of(step_deg):
    m = abs(step_deg)
    for name, lo, hi in BUCKETS:
        if lo < m <= hi:
            return name
    return BUCKETS[-1][0]


def make_sequence(angle_set_deg, n_steps, rng, start_deg=0.0):
    """
    產生隨機目標角度序列（絕對角度，-180 ~ 180）
      1. 依步階大小分組，輪流從每組抽一個大小 → 每組都會出現
      2. 打亂順序，方向隨機正負
    """
    mags = sorted({float(a) for a in angle_set_deg if 0 < float(a) <= 175})
    groups = [[m for m in mags if lo < m <= hi] for _, lo, hi in BUCKETS]
    groups = [g for g in groups if g]
    picks = [rng.choice(groups[i % len(groups)]) for i in range(n_steps)]
    rng.shuffle(picks)
    seq, cur = [], start_deg
    for m in picks:
        cur = wrap_deg(cur + rng.choice((-1.0, 1.0)) * m)
        seq.append(round(cur, 2))
    return seq


# =====================================================================
# 5. 分析：單一步階
# =====================================================================

def analyze_step(times, angles, powers, prev_deg, target_deg, hold_sec, band_deg, weights):
    """
    分析一個步階（times 從 0 開始），回傳指標與這一步的分數

        riseSec      10% → 90% 的時間（沒到 90% 為 None）
        overshootPct 往步階方向超過目標的最大量 / 實際移動量 × 100
        settleSec    之後一直在 ±band 內的起始時間（最後仍在外面為 None）
        sseDeg       最後 30% 時間的平均 |誤差|
        oscCount     誤差正負號變化次數（忽略 < 0.5°）
        satFrac      |功率| ≥ 0.98 的時間比例
        chatterHz    最後 30% 時間功率正負號變化頻率
    """
    step = wrap_deg(target_deg - prev_deg)
    errors = [wrap_deg(target_deg - a) for a in angles]
    n = len(times)

    # 5-1 以「實際起始角度」算移動量：上一步沒到位時，過衝與上升時間才不會算錯
    move = errors[0] if abs(errors[0]) >= 1.0 else step
    sign = 1.0 if move >= 0 else -1.0

    # 5-2 上升時間
    t10 = t90 = None
    for t, e in zip(times, errors):
        progress = 1.0 - e / move
        if t10 is None and progress >= 0.1:
            t10 = t
        if progress >= 0.9:
            t90 = t
            break
    rise = (t90 - (t10 or 0.0)) if t90 is not None else None

    # 5-3 過衝
    beyond = max([-e * sign for e in errors] + [0.0])
    overshoot_pct = beyond / abs(move) * 100.0

    # 5-4 穩定時間：從最後一個超出範圍的點往後算
    settle = 0.0
    for i in range(n - 1, -1, -1):
        if abs(errors[i]) > band_deg:
            settle = times[i + 1] if i + 1 < n else None
            break

    # 5-5 穩態誤差與抖動（最後 30%）
    tail = [i for i in range(n) if times[i] >= hold_sec * 0.7]
    sse = sum(abs(errors[i]) for i in tail) / len(tail) if tail else abs(errors[-1])
    flips, last = 0, 0
    for i in tail:
        s = 0 if abs(powers[i]) < 0.02 else (1 if powers[i] > 0 else -1)
        if s:
            flips += (last != 0 and s != last)
            last = s
    tail_dur = (times[tail[-1]] - times[tail[0]]) if len(tail) > 1 else 0
    chatter = flips / tail_dur if tail_dur > 0 else 0.0

    # 5-6 振盪次數（有遲滯，雜訊不算）
    osc, last = 0, 0
    for e in errors:
        s = 0 if abs(e) < 0.5 else (1 if e > 0 else -1)
        if s:
            osc += (last != 0 and s != last)
            last = s

    sat = sum(1 for p in powers if abs(p) >= 0.98) / n if n else 0.0

    # 5-7 這一步的分數（越小越好）
    w = weights
    cost = (w["settleSec"] * (settle if settle is not None else hold_sec)
            + w["overshootPct"] * overshoot_pct + w["sseDeg"] * sse
            + w["oscCount"] * osc + w["chatterHz"] * chatter
            + w["unsettled"] * (1 if settle is None else 0))

    return {
        "prevDeg": prev_deg, "targetDeg": target_deg, "stepDeg": round(step, 2), "bucket": bucket_of(step),
        "riseSec": rise, "overshootPct": overshoot_pct, "settleSec": settle,
        "sseDeg": sse, "oscCount": osc, "satFrac": sat, "chatterHz": chatter, "cost": cost,
    }


# =====================================================================
# 6. 分析：整次測試與評分
# =====================================================================

def analyze_trial(result, cfg):
    """把取樣切成每個步階，算每顆 pod 的指標與總分"""
    cols, rows = result["columns"], result["rows"]
    hold, settle, steps = result["holdSec"], result["settleSec"], result["stepsDeg"]
    band = float(cfg["analysis"]["settleBandDeg"])
    weights = cfg["weights"]
    it = cols.index("tSec")

    pods = {}
    for pod in result["pods"]:
        ia, ip = cols.index(pod + "_angleDeg"), cols.index(pod + "_power")
        segments, prev = [], result["startDeg"]
        for k, target in enumerate(steps):
            t0 = settle + k * hold
            seg = [r for r in rows if t0 <= r[it] < t0 + hold]
            if len(seg) >= 5 and abs(wrap_deg(target - prev)) >= 0.5:
                segments.append(analyze_step([r[it] - t0 for r in seg], [r[ia] for r in seg],
                                             [r[ip] for r in seg], prev, target, hold, band, weights))
            prev = target
        pods[pod] = summarize_pod(segments, hold, result["gains"][pod], band)

    loop_hz = (len(rows) - 1) / (rows[-1][it] - rows[0][it]) if len(rows) > 1 else 0
    return {"pods": pods, "loopHz": loop_hz}


def _avg(items, key, missing=None):
    vals = [s[key] if s[key] is not None else missing for s in items]
    vals = [v for v in vals if v is not None]
    return sum(vals) / len(vals) if vals else None


def _max(items, key):
    vals = [s[key] for s in items if s[key] is not None]
    return max(vals) if vals else None


def summarize_pod(segments, hold, gains, band):
    """彙整一顆 pod：總分 = 各組平均分數的平均（每組權重相同）"""
    big = [s for s in segments if s["bucket"] in ("large", "xlarge")]
    small = [s for s in segments if s["bucket"] == "small"]
    bucket_cost = {}
    for name, _, _ in BUCKETS:
        seg = [s for s in segments if s["bucket"] == name]
        if seg:
            bucket_cost[name] = sum(s["cost"] for s in seg) / len(seg)

    summary = {
        "gains": gains,
        "cost": round(sum(bucket_cost.values()) / len(bucket_cost), 4) if bucket_cost else None,
        "bucketCost": {k: round(v, 4) for k, v in bucket_cost.items()},
        "bigRiseSec": _avg(big, "riseSec"),
        "bigSettleSec": _avg(big, "settleSec", hold),
        "bigOvershootPct": _max(big, "overshootPct"),
        "bigOscCount": _avg(big, "oscCount"),
        "bigSatFrac": _avg(big, "satFrac"),
        "smallSettleSec": _avg(small, "settleSec", hold),
        "smallOvershootPct": _max(small, "overshootPct"),
        "overshootPct": _max(segments, "overshootPct"),
        "sseDeg": _avg(segments, "sseDeg"),
        "smallSseDeg": _avg(small, "sseDeg"),
        "chatterHz": _avg(segments, "chatterHz"),
        "unsettledCount": sum(1 for s in segments if s["settleSec"] is None),
        "segmentCount": len(segments),
        "segments": segments,
    }
    summary["issues"] = issues_of(summary, band)
    return summary


def issues_of(s, band):
    """把指標翻成問題清單（給人看）"""
    out = []
    if s["unsettledCount"]:
        out.append(f"{s['unsettledCount']}/{s['segmentCount']} 步沒到位（±{band:g}°）")
    if (s["overshootPct"] or 0) > 8:
        out.append(f"過衝 {s['overshootPct']:.0f}%")
    if (s["bigOscCount"] or 0) >= 2:
        out.append(f"振盪 {s['bigOscCount']:.1f} 次")
    if (s["smallSseDeg"] or 0) > 1.5:
        out.append(f"小步穩態誤差 {s['smallSseDeg']:.1f}°")
    if (s["bigSettleSec"] or 0) > 0.45:
        out.append(f"大步慢（{s['bigSettleSec']:.2f} s）")
    if (s["chatterHz"] or 0) > 15:
        out.append(f"停住時抖動 {s['chatterHz']:.0f} Hz")
    return out or ["良好"]


# =====================================================================
# 7. 規則建議（自動調參探索時有一定機率採用）
# =====================================================================

def suggest(s, cfg):
    """依問題給下一組增益；只動 config 允許調的參數，並夾在範圍內。沒建議回傳 None"""
    tune = cfg["tune"]
    g = dict(s["gains"])
    new = dict(g)
    reasons = []
    overshoot = s["overshootPct"] or 0
    osc = s["bigOscCount"] or 0

    # 7-1 過衝 / 振盪：先加 D，D 已偏大才降 P
    if overshoot > 8 or osc >= 2:
        if tune["params"]["kD"] and new["kD"] < 0.12 * new["kP"]:
            new["kD"] = max(new["kD"] * 1.6, 0.03 * new["kP"])
            reasons.append("過衝/振盪 → 加 D")
        elif tune["params"]["kP"]:
            new["kP"] *= 0.8
            reasons.append("過衝/振盪 → 降 P")
    # 7-2 大步慢且功率沒飽和：加 P
    # * 加 P 時 D 照比例一起加，維持 D/P 比例，才不會因為阻尼不夠而過衝
    elif (s["bigSettleSec"] or 0) > 0.4 and (s["bigSatFrac"] or 0) < 0.6 and tune["params"]["kP"]:
        _raise_p(new, 1.5, tune)
        reasons.append("大步慢 → 加 P（D 照比例）")

    # 7-3 小步卡住（靜摩擦）：加 F，F 已偏大改加 P
    if (s["smallSseDeg"] or 0) > 1.5 and overshoot < 8:
        if tune["params"]["kF"] and new["kF"] < 0.6 * tune["bounds"]["kF"][1]:
            new["kF"] += 0.015
            reasons.append("小步卡住 → 加 F")
        elif tune["params"]["kP"]:
            _raise_p(new, 1.3, tune)
            reasons.append("小步卡住 → 加 P（D 照比例）")

    # 7-4 停住時抖動：降 D 或 F
    if (s["chatterHz"] or 0) > 15:
        if tune["params"]["kD"] and new["kD"] > 0:
            new["kD"] *= 0.7
            reasons.append("抖動 → 降 D")
        elif tune["params"]["kF"] and new["kF"] > 0:
            new["kF"] *= 0.7
            reasons.append("抖動 → 降 F")

    if not reasons:
        return None
    return clip_gains(new, cfg), "；".join(reasons)


# * 規則加 P 時 kD 至少是 kP 的這個比例：kD ≈ 0 時乘倍數還是 0，加 P 會變成沒有阻尼而過衝
MIN_D_RATIO_ON_RAISE_P = 0.03


def _raise_p(g, factor, tune):
    """kP 乘 factor；kD 照同倍數加，且至少 MIN_D_RATIO_ON_RAISE_P × 新 kP"""
    g["kP"] *= factor
    if tune["params"]["kD"]:
        g["kD"] = max(g["kD"] * factor, MIN_D_RATIO_ON_RAISE_P * g["kP"])


def clip_gains(g, cfg):
    out = {}
    for p in PARAMS:
        lo, hi = cfg["tune"]["bounds"][p]
        out[p] = round(min(max(float(g[p]), lo), hi), 5)
    return out


# =====================================================================
# 7-1 分階段調參：起動功率、繼電器、公式
# =====================================================================

# * Ziegler–Nichols 臨界增益法的常用表（kP = a × Ku，Td = b × Tu，Ti = c × Tu）
# *   轉向 pod 不希望過衝，預設用「少量過衝」；I 一律先不開（c 只是給人參考）
TUNING_RULES = {
    "zn_classic": {"label": "ZN 經典", "kP": 0.6, "Td": 1 / 8, "Ti": 1 / 2},
    "zn_some_overshoot": {"label": "ZN 少量過衝", "kP": 0.33, "Td": 1 / 3, "Ti": 1 / 2},
    "zn_no_overshoot": {"label": "ZN 不過衝", "kP": 0.2, "Td": 1 / 3, "Ti": 1 / 2},
    "zn_pd": {"label": "ZN PD", "kP": 0.8, "Td": 1 / 8, "Ti": None},
}


def analyze_ramp(result, scale):
    """斜坡測試 → 每顆 pod {pos, neg, kF}；kF = 起動功率（正反平均）× scale，量不到就是 None"""
    out = {}
    for pod in PODS:
        b = (result.get("breakaway") or {}).get(pod) or {}
        vals = [v for v in (b.get("pos"), b.get("neg")) if v is not None]
        out[pod] = {"pos": b.get("pos"), "neg": b.get("neg"),
                    "kF": round(sum(vals) / len(vals) * scale, 5) if len(vals) == 2 else None}
    return out


def analyze_relay(result, amplitude, hysteresis_deg, center_deg, skip_sec):
    """
    繼電器測試 → 每顆 pod {aDeg, TuSec, Ku, cycles}
      Ku = 4d / (π √(a² − ε²))  （描述函數，含遲滯 ε；a、ε 用 rad → Ku 單位 power/rad）
      Tu = 誤差往上穿過 0 的平均間隔
    ! 前 skip_sec 秒（回中心 + 第一個週期）不算，振盪還沒穩定
    """
    cols = result["columns"]
    rows = [r for r in result["rows"] if r[0] >= skip_sec]
    eps = math.radians(hysteresis_deg)
    out = {}
    for pod in PODS:
        ia = cols.index(pod + "_angleDeg")
        t = [r[0] for r in rows]
        e = [wrap_deg(center_deg - r[ia]) for r in rows]
        ups = []
        for i in range(1, len(e)):
            if e[i - 1] < 0 <= e[i]:
                # 線性內插穿越時間
                f = -e[i - 1] / (e[i] - e[i - 1]) if e[i] != e[i - 1] else 0.0
                ups.append(t[i - 1] + f * (t[i] - t[i - 1]))
        if len(ups) < 3:
            out[pod] = {"aDeg": None, "TuSec": None, "Ku": None, "cycles": max(0, len(ups) - 1)}
            continue
        if len(ups) >= 4:
            ups = ups[1:]   # 第一個週期還在從起點靠過來，不算
        periods = [b - a for a, b in zip(ups, ups[1:])]
        amps = []
        for a0, a1 in zip(ups, ups[1:]):
            seg = [ei for ti, ei in zip(t, e) if a0 <= ti < a1]
            if seg:
                amps.append((max(seg) - min(seg)) / 2)
        a_rad = math.radians(sum(amps) / len(amps))
        ku = 4 * amplitude / (math.pi * math.sqrt(max(a_rad ** 2 - eps ** 2, (0.2 * a_rad) ** 2)))
        out[pod] = {"aDeg": round(math.degrees(a_rad), 3), "TuSec": round(sum(periods) / len(periods), 4),
                    "Ku": round(ku, 4), "cycles": len(periods)}
    return out


def gains_from_rule(ku, tu, rule, kf, cfg):
    """公式算 kP、kD（kD = kP × Td，單位 power/(rad/s)）；I 先設 0"""
    r = TUNING_RULES[rule]
    kp = r["kP"] * ku
    return clip_gains({"kP": kp, "kI": 0.0, "kD": kp * r["Td"] * tu, "kF": kf}, cfg)


# =====================================================================
# 8. 檔案工具
# =====================================================================

def read_json(path, default):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (FileNotFoundError, json.JSONDecodeError):
        return copy.deepcopy(default)


def write_json(path, obj, indent=None):
    """原子寫入：先寫暫存檔再替換，讀的人不會讀到寫一半的檔案"""
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=indent)
    os.replace(tmp, path)
