"""
自動調參引擎（在 serve 程序裡用背景執行緒跑）

每一輪：
    1. 讀 config.json（儀表板改的值，下一輪就生效）
    2. 每顆 pod 決定這輪要測哪組增益（四顆在同一次測試裡同時跑）：
         explore  在目前最佳（incumbent）附近擾動 1~2 個參數，或採用規則建議
         retest   每 retestEvery 輪重測目前最佳 → 它的分數是多次平均（隨機角度有雜訊）
         confirm  剛被接受的新組合再測一次，平均後比舊的差就退回
         locked   儀表板鎖定的 pod，只重測目前最佳
    3. 送增益 → 產生隨機角度 → 跑測試 → 分析
    4. 更新 incumbent 與擾動步長 sigma（成功 ×1.4、失敗 ×0.92，約等於 1/5 成功率法則）
    5. 寫 history.json、runs/、tuner_state.json（程式重開可以接著跑）

分區：
    1. 常數與路徑
    2. 建構與狀態
    3. 對外控制（start / pause / resume / stop / seed / manual）
    4. 主迴圈
    5. 每顆 pod 的策略
    6. 紀錄
"""

import math
import os
import random
import threading
import time
import traceback

import tuner_core as core

# =====================================================================
# 1. 常數與路徑
# =====================================================================

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "config.json")
STATE_PATH = os.path.join(HERE, "tuner_state.json")
HISTORY_PATH = os.path.join(HERE, "history.json")
RUNS_DIR = os.path.join(HERE, "runs")

SIGMA_UP = 1.4        # 接受新組合時步長放大
SIGMA_DOWN = 0.92     # 沒接受時步長縮小
SIGMA_MIN, SIGMA_MAX = 0.03, 1.2
KEEP_COSTS = 8        # incumbent 最多保留幾次分數做平均


def mean(xs):
    xs = [x for x in xs if x is not None]
    return sum(xs) / len(xs) if xs else None


# =====================================================================
# 2. 建構與狀態
# =====================================================================

class AutoTuner:
    def __init__(self, robot_url):
        self.robot = core.Robot(robot_url)
        self.lock = threading.RLock()
        self.rng = random.Random()
        self.thread = None
        self.stop_flag = False
        self.pause_flag = False
        self.status = {"state": "idle", "message": "尚未開始", "round": 0, "progress": 0.0,
                       "phase": "", "lastError": None, "updated": time.time()}
        self.state = core.read_json(STATE_PATH, {"round": 0, "pods": {}})
        self.history = core.read_json(HISTORY_PATH, {"meta": {}, "trials": []})
        self.status["round"] = self.state.get("round", 0)
        if not os.path.exists(CONFIG_PATH):
            core.write_json(CONFIG_PATH, core.merge_config({}), indent=1)

    # 2-1 設定檔
    def load_config(self):
        return core.merge_config(core.read_json(CONFIG_PATH, {}))

    def save_config(self, cfg):
        cfg = core.validate_config(core.merge_config(cfg))
        with self.lock:
            cfg["version"] = int(self.load_config().get("version", 0)) + 1
            core.write_json(CONFIG_PATH, cfg, indent=1)
        return cfg

    def get_status(self):
        with self.lock:
            s = dict(self.status)
            s["plannedRounds"] = int(self.load_config()["rounds"])
            s["pods"] = {p: self._pod_public(p) for p in core.PODS if p in self.state.get("pods", {})}
            return s

    def _pod_public(self, pod):
        ps = self.state["pods"][pod]
        return {"incumbent": ps["incumbent"], "incCost": mean(ps["incCosts"][-KEEP_COSTS:]),
                "incSamples": len(ps["incCosts"]), "sigma": ps["sigma"], "mode": ps["mode"],
                "accepts": ps["accepts"], "tries": ps["tries"]}

    def _set(self, **kw):
        with self.lock:
            self.status.update(kw)
            self.status["updated"] = time.time()

    # =====================================================================
    # 3. 對外控制
    # =====================================================================

    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, fresh=False):
        """開始（fresh=True：舊紀錄備份後重新開始；False：接著上次的輪數與最佳值）"""
        with self.lock:
            if self.running():
                raise RuntimeError("已經在跑了")
            if fresh:
                self._backup_and_reset()
            self.stop_flag = False
            self.pause_flag = False
            self.thread = threading.Thread(target=self._run, name="AutoTuner", daemon=True)
            self.thread.start()

    def pause(self):
        self.pause_flag = True
        self._set(message="這一輪跑完後暫停")

    def resume(self):
        self.pause_flag = False
        self._set(state="running", message="繼續")

    def stop(self):
        self.stop_flag = True
        self.pause_flag = False
        try:
            self.robot.stop()
        except core.RobotError:
            pass

    def seed(self, pod, gains):
        """把某顆 pod 的目前最佳換成指定值（分數清空，之後重新累積）"""
        cfg = self.load_config()
        with self.lock:
            ps = self._ensure_pod(pod, core.clip_gains(gains, cfg), cfg)
            ps["incumbent"] = core.clip_gains(gains, cfg)
            ps["incCosts"] = []
            ps["mode"] = "explore"
            ps["prev"] = None
            core.write_json(STATE_PATH, self.state)

    def manual_trial(self, gains_by_pod, label="手動測試"):
        """不在自動調參時，用指定增益跑一次（不影響 incumbent）"""
        if self.running() and not self.status["state"] == "paused":
            raise RuntimeError("自動調參進行中，請先暫停或停止")
        if self.status.get("phase") == "manual":
            raise RuntimeError("手動測試進行中")

        def work():
            try:
                self._set(phase="manual", message="手動測試中")
                cfg = self.load_config()
                self.robot.set_gains({p: g for p, g in gains_by_pod.items()})
                time.sleep(0.15)
                self._run_one(cfg, roles={p: "manual" for p in core.PODS}, kind="manual", label=label)
                self._set(phase="", message="手動測試完成")
            except Exception as e:
                self._set(phase="", message="手動測試失敗", lastError=str(e))
        threading.Thread(target=work, daemon=True).start()

    def add_note(self, text, seq=None):
        with self.lock:
            trials = self.history["trials"]
            if not trials:
                raise RuntimeError("還沒有紀錄")
            target = trials[-1] if seq is None else next(t for t in trials if t["seq"] == seq)
            target["note"] = text
            core.write_json(HISTORY_PATH, self.history)
            return target["seq"]

    def _backup_and_reset(self):
        stamp = time.strftime("%Y%m%d_%H%M%S")
        for path in (HISTORY_PATH, STATE_PATH):
            if os.path.exists(path):
                os.replace(path, path.replace(".json", f"_{stamp}.json"))
        if os.path.isdir(RUNS_DIR):
            os.replace(RUNS_DIR, RUNS_DIR + "_" + stamp)
        self.state = {"round": 0, "pods": {}}
        self.history = {"meta": {"sessionStarted": time.strftime("%Y-%m-%d %H:%M:%S")}, "trials": []}
        core.write_json(STATE_PATH, self.state)
        core.write_json(HISTORY_PATH, self.history)
        self._set(round=0)

    # =====================================================================
    # 4. 主迴圈
    # =====================================================================

    def _run(self):
        self._set(state="running", message="開始", lastError=None)
        fails = 0
        while not self.stop_flag:
            try:
                cfg = self.load_config()

                # 4-1 輪數到了
                if self.state["round"] >= int(cfg["rounds"]):
                    self._set(state="done", message=f"完成 {self.state['round']} 輪")
                    return

                # 4-2 暫停
                if self.pause_flag or self.status.get("phase") == "manual":
                    if self.pause_flag:
                        self._set(state="paused", message="已暫停（按繼續）")
                    time.sleep(0.5)
                    continue

                # 4-3 機器要已按 START，電壓要夠
                st = self.robot.state()
                if not st.get("ok") or not st.get("started"):
                    self._set(state="waiting", message="等待機器：請在 Driver Station 按 INIT → START")
                    time.sleep(1.5)
                    continue
                if st.get("voltage", 99) < float(cfg["safety"]["minVoltage"]):
                    self.pause_flag = True
                    self._set(state="paused", message=f"電池 {st['voltage']:.2f} V 低於下限，已暫停（換電池後按繼續）")
                    continue

                # 4-4 決定每顆 pod 這輪的增益並送出
                self._set(state="running", message=f"第 {self.state['round'] + 1} 輪")
                plan, roles, reasons = {}, {}, {}
                for pod, g in zip(core.PODS, (p["gains"] for p in self._robot_pods(st))):
                    gains, role, why = self._choose(pod, g, cfg)
                    plan[pod], roles[pod], reasons[pod] = gains, role, why
                self.robot.set_gains(plan)
                time.sleep(0.15)   # 等機器主迴圈套用

                # 4-5 跑測試、更新
                entry = self._run_one(cfg, roles, kind="auto", reasons=reasons)
                self._update_pods(entry, cfg)
                fails = 0

            except core.TrialAborted:
                self._set(message="測試被中斷")
            except core.RobotError as e:
                fails += 1
                self._set(state="waiting", message=f"機器錯誤（第 {fails} 次）：{e}", lastError=str(e))
                time.sleep(min(2.0 * fails, 10.0))
            except Exception as e:
                self._set(state="error", message="程式錯誤，已停止", lastError=traceback.format_exc())
                return
        self._set(state="stopped", message="已停止", phase="")

    def _robot_pods(self, st):
        """機器回報的四顆 pod 目前增益（順序 FL, FR, BL, BR）"""
        by_name = {p["name"]: p for p in st["pods"]}
        return [{"gains": {k: by_name[pod][k] for k in core.PARAMS}} for pod in core.PODS]

    def _run_one(self, cfg, roles, kind, reasons=None, label=""):
        """跑一次測試 → 分析 → 存檔，回傳 history 的這一筆"""
        t = cfg["trial"]
        steps = core.make_sequence(t["angleSetDeg"], int(t["stepsPerTrial"]), self.rng)
        self._set(phase="trial", progress=0.0)
        result = self.robot.run_trial(steps, float(t["holdSec"]), float(t["settleSec"]),
                                      on_progress=lambda p: self._set(progress=p),
                                      should_abort=lambda: self.stop_flag)
        self._set(phase="analyze", progress=1.0)
        analysis = core.analyze_trial(result, cfg)
        return self._record(result, analysis, roles, kind, reasons or {}, label, cfg)

    # =====================================================================
    # 5. 每顆 pod 的策略
    # =====================================================================

    def _ensure_pod(self, pod, gains, cfg):
        pods = self.state.setdefault("pods", {})
        if pod not in pods:
            pods[pod] = {"incumbent": core.clip_gains(gains, cfg), "incCosts": [],
                         "sigma": float(cfg["tune"]["initialSigma"]), "mode": "explore",
                         "prev": None, "candidate": None, "accepts": 0, "tries": 0}
        return pods[pod]

    def _choose(self, pod, robot_gains, cfg):
        """回傳 (這輪要測的增益, 角色, 理由)"""
        ps = self._ensure_pod(pod, robot_gains, cfg)
        inc = core.clip_gains(ps["incumbent"], cfg)
        next_round = self.state["round"] + 1
        ps["candidate"] = None

        if cfg["pods"].get(pod, {}).get("lock"):
            return inc, "locked", "鎖定"
        if not ps["incCosts"]:
            return inc, "retest", "先量目前最佳"
        if ps["mode"] == "confirm":
            return inc, "confirm", "確認新組合"
        if next_round % int(cfg["tune"]["retestEvery"]) == 0:
            return inc, "retest", "定期重測"

        # 5-1 探索：一定機率採用規則建議，否則隨機擾動
        if self.rng.random() < float(cfg["tune"]["ruleProbability"]) and ps.get("lastSummary"):
            s = dict(ps["lastSummary"], gains=inc)
            sug = core.suggest(s, cfg)
            if sug and sug[0] != inc:
                ps["candidate"] = sug[0]
                return sug[0], "explore", "規則：" + sug[1]
        cand = self._perturb(inc, ps["sigma"], cfg)
        ps["candidate"] = cand
        return cand, "explore", f"隨機擾動 σ={ps['sigma']:.2f}"

    def _perturb(self, gains, sigma, cfg):
        """對數空間擾動 1~2 個參數：x' = exp(log(x + c) + N(0, σ)) − c，c = 範圍的 5%"""
        tune = cfg["tune"]
        enabled = [p for p in core.PARAMS if tune["params"].get(p)]
        new = dict(gains)
        if not enabled:
            return new
        k = 1 if (len(enabled) == 1 or self.rng.random() < 0.6) else 2
        for p in self.rng.sample(enabled, k):
            lo, hi = tune["bounds"][p]
            c = max(0.05 * (hi - lo), 1e-4)
            new[p] = math.exp(math.log(new[p] + c) + self.rng.gauss(0.0, sigma)) - c
        return core.clip_gains(new, cfg)

    def _update_pods(self, entry, cfg):
        """依這輪結果更新每顆 pod 的 incumbent 與步長"""
        margin = float(cfg["tune"]["acceptMarginPct"]) / 100.0
        with self.lock:
            for pod, s in entry["pods"].items():
                ps = self.state["pods"][pod]
                cost, role = s["cost"], s["role"]
                if cost is None:
                    continue
                accepted = None

                if role in ("retest", "locked"):
                    ps["incCosts"] = (ps["incCosts"] + [cost])[-KEEP_COSTS:]

                elif role == "confirm":
                    ps["incCosts"].append(cost)
                    prev = ps.get("prev")
                    if prev and mean(ps["incCosts"]) > mean(prev["incCosts"]):
                        ps["incumbent"], ps["incCosts"] = prev["incumbent"], prev["incCosts"]
                        ps["sigma"] = max(SIGMA_MIN, ps["sigma"] * SIGMA_DOWN)
                        accepted = False
                        s["reason"] += " → 平均後較差，退回"
                    else:
                        accepted = True
                        s["reason"] += " → 確認保留"
                    ps["mode"], ps["prev"] = "explore", None

                elif role == "explore":
                    ps["tries"] += 1
                    inc_mean = mean(ps["incCosts"])
                    if inc_mean is not None and cost < inc_mean * (1.0 - margin):
                        ps["prev"] = {"incumbent": ps["incumbent"], "incCosts": ps["incCosts"]}
                        ps["incumbent"], ps["incCosts"] = s["gains"], [cost]
                        ps["mode"] = "confirm"
                        ps["accepts"] += 1
                        ps["sigma"] = min(SIGMA_MAX, ps["sigma"] * SIGMA_UP)
                        accepted = True
                    else:
                        ps["sigma"] = max(SIGMA_MIN, ps["sigma"] * SIGMA_DOWN)
                        accepted = False

                # 5-2 規則建議要看「目前最佳」的表現，所以只在測的是目前最佳時記下來
                if all(abs(s["gains"][k] - ps["incumbent"][k]) < 1e-6 for k in core.PARAMS):
                    ps["lastSummary"] = {k: s[k] for k in (
                        "overshootPct", "bigOscCount", "bigSettleSec", "bigSatFrac", "smallSseDeg", "chatterHz")}

                s["accepted"] = accepted
                s["incumbentAfter"] = {"gains": ps["incumbent"], "cost": mean(ps["incCosts"]),
                                       "samples": len(ps["incCosts"]), "sigma": ps["sigma"]}

            self.state["round"] += 1
            entry["round"] = self.state["round"]
            self.status["round"] = self.state["round"]
            core.write_json(STATE_PATH, self.state)
            core.write_json(HISTORY_PATH, self.history)

    # =====================================================================
    # 6. 紀錄
    # =====================================================================

    def _record(self, result, analysis, roles, kind, reasons, label, cfg):
        with self.lock:
            trials = self.history.setdefault("trials", [])
            seq = (trials[-1]["seq"] + 1) if trials else 1
            os.makedirs(RUNS_DIR, exist_ok=True)
            run_name = f"runs/trial_{seq:04d}.json"
            core.write_json(os.path.join(HERE, run_name), {"result": result, "analysis": analysis})

            pods = {}
            for pod, s in analysis["pods"].items():
                pods[pod] = {k: v for k, v in s.items() if k != "segments"}
                pods[pod]["role"] = roles.get(pod, kind)
                pods[pod]["reason"] = reasons.get(pod, "")
                pods[pod]["accepted"] = None
            entry = {
                "seq": seq, "round": self.state.get("round", 0) if kind == "manual" else None,
                "kind": kind, "label": label, "time": time.strftime("%H:%M:%S"),
                "voltage": result.get("voltageStart"), "loopHz": round(analysis["loopHz"], 1),
                "stepsDeg": result["stepsDeg"], "file": run_name, "note": "", "pods": pods,
                "configVersion": cfg.get("version"),
            }
            trials.append(entry)
            self.history.setdefault("meta", {})["plannedRounds"] = int(cfg["rounds"])
            core.write_json(HISTORY_PATH, self.history)
            return entry
