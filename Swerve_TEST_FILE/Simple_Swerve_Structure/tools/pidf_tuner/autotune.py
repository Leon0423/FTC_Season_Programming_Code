"""
自動調參引擎（在 serve 程序裡用背景執行緒跑）

① PIDF 分階段（staged.method = "staged"，預設）：
    A. 斜坡   功率從 0 慢慢加，量每顆 pod 開始轉動的功率 → kF
    B. 繼電器 ±(kF + d) 讓 pod 小幅振盪，量振幅 a、週期 Tu → Ku = 4d / (π √(a² − ε²))
    C. 公式   Ziegler–Nichols（staged.rule）算 kP、kD，I = 0
    D. 微調   從公式值開始，用下面的搜尋法小範圍微調（不大跳、步長較小）
    staged.method = "search" 則跳過 A~C，直接從機器目前的增益開始搜尋

每一輪（D 微調 / search）：
    1. 讀 config.json（儀表板改的值，下一輪就生效）
    2. 每顆 pod 決定這輪要測哪組增益（四顆在同一次測試裡同時跑）：
         explore  在目前最佳（incumbent）附近擾動，或採用規則建議（擾動方式見 5. _perturb）：
                  大跳 25%、P/D 等比例、改 D/P 比例、單軸改 1~2 個參數
         retest   每 retestEvery 輪重測目前最佳 → 它的分數是多次平均（隨機角度有雜訊）
         confirm  剛被接受的新組合再測一次，平均後比舊的差就退回
         locked   儀表板鎖定的 pod，只重測目前最佳
    3. 送增益 → 產生隨機角度 → 跑測試 → 分析
    4. 更新 incumbent 與擾動步長 sigma（成功 ×1.4、失敗 ×0.92，約等於 1/5 成功率法則）
    5. 寫 history.json、runs/、tuner_state.json（程式重開可以接著跑）

兩個階段分開跑，一次只跑一個，跑完就停（不會自動接下一個）：
    stage="pidf"     四顆 pod 轉向 PIDF，收斂或輪數用完就結束
    stage="heading"  heading hold 的 kP（見 7.），輪數用完就結束；使用者在儀表板按 ② 的開始才會跑
    同樣的 incumbent / retest / confirm 策略，只搜尋 kP（一維、對數空間擾動）
    紀錄寫 heading_history.json、runs/heading_XXXX.json
    ! 驅動馬達會出力、整台車原地轉：車子要放在地上

分區：
    1. 常數與路徑
    2. 建構與狀態
    3. 對外控制（start / pause / resume / stop / seed / manual）
    4. 主迴圈
    5. 每顆 pod 的策略
    5-5 分階段：斜坡 / 繼電器 / 公式
    6. 紀錄
    7. Heading hold 階段
"""

import math
import os
import random
import threading
import time
import traceback

import heading as hd
import tuner_core as core

# =====================================================================
# 1. 常數與路徑
# =====================================================================

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "config.json")
STATE_PATH = os.path.join(HERE, "tuner_state.json")
HISTORY_PATH = os.path.join(HERE, "history.json")
HEADING_HISTORY_PATH = os.path.join(HERE, "heading_history.json")
RUNS_DIR = os.path.join(HERE, "runs")

SIGMA_UP = 1.4        # 接受新組合時步長放大
SIGMA_DOWN = 0.92     # 沒接受時步長縮小
SIGMA_MIN, SIGMA_MAX = 0.03, 1.2
KEEP_COSTS = 8        # incumbent 最多保留幾次分數做平均
# * 以下「等比例」與「大跳」的參數用離線模擬（mock 物理、150 輪 × 4 次）比較後選的；環境變數只給離線比較用
SCALE_SIGMA_MULT = float(os.environ.get("TUNER_SCALE_MULT", "2.0"))   # 「P、D 等比例」擾動的步長倍數
SCALE_SIGMA_MIN = 0.25    # 「P、D 等比例」擾動的最小步長：σ 縮很小時仍能沿谷底跨大步
JUMP_PROB = float(os.environ.get("TUNER_JUMP_PROB", "0.25"))   # 探索時「大跳」的機率
RULE_FAIL_LIMIT = 2       # 規則建議連續失敗幾次就暫停規則
RULE_COOLDOWN = 10        # 暫停規則的探索次數
MIN_JUMPS = int(os.environ.get("TUNER_MIN_JUMPS", "12"))   # 每顆 pod 至少試過幾次「大跳」才可以判定收斂
FINE_BOX = {"kP": (1 / 3, 3.0), "kD": (1 / 3, 3.0), "kF": (0.7, 1.3)}   # D 微調：相對公式值的倍數範圍
JUMP_RATIO = (0.01, 0.08)  # 大跳時 D/P 比例的範圍（對數均勻抽）：有阻尼，不會跳到只有 P 的強烈振盪
# ! 大跳的 kP 會抽到 tune.bounds.kP 的上限附近：實機第一次用時，上限先設保守一點，看過再放寬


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
                       "phase": "", "stage": None, "lastError": None, "updated": time.time()}
        self.stage = None   # 目前（或最後一次）在跑的階段：pidf / heading
        self.state = core.read_json(STATE_PATH, {"round": 0, "pods": {}})
        self.history = core.read_json(HISTORY_PATH, {"meta": {}, "trials": []})
        self.heading_history = core.read_json(HEADING_HISTORY_PATH, {"trials": []})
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
            s["pidfConvergedRound"] = self.state.get("pidfConvergedRound")
            s["staged"] = self.state.get("staged")
            s["heading"] = self._heading_public()
            return s

    def _pod_public(self, pod):
        ps = self.state["pods"][pod]
        return {"incumbent": ps["incumbent"], "incCost": mean(ps["incCosts"][-KEEP_COSTS:]),
                "incSamples": len(ps["incCosts"]), "sigma": ps["sigma"], "mode": ps["mode"],
                "accepts": ps["accepts"], "tries": ps["tries"],
                "jumps": ps.get("jumps", 0), "minJumps": self._min_jumps(), "ruleCooldown": ps.get("ruleCooldown", 0)}

    def _set(self, **kw):
        with self.lock:
            self.status.update(kw)
            self.status["updated"] = time.time()

    # =====================================================================
    # 3. 對外控制
    # =====================================================================

    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, stage="pidf", fresh=False):
        """
        開始某個階段（一次只能跑一個）
          stage  pidf / heading
          fresh  True：只備份並清掉這個階段的紀錄，從第 1 輪開始；False：接著上次的輪數與最佳值
        """
        if stage not in ("pidf", "heading"):
            raise ValueError("未知階段 " + str(stage))
        with self.lock:
            if self.running():
                name = "① PIDF" if self.stage == "pidf" else "② Heading Hold"
                raise RuntimeError(f"{name} 正在跑，請先結束它")
            if fresh:
                self._backup_and_reset(stage)
            self.stage = stage
            self.stop_flag = False
            self.pause_flag = False
            self._set(stage=stage)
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

    def add_note(self, text, seq=None, target="auto"):
        """
        評語寫進某一筆紀錄（儀表板會顯示）
        target：pidf / heading / auto（auto = 最近在跑 heading 就寫 heading 紀錄，否則寫 PIDF 紀錄）
        """
        with self.lock:
            if target == "auto":
                target = "heading" if (self.stage == "heading" and self.heading_history.get("trials")) else "pidf"
            book, path = ((self.heading_history, HEADING_HISTORY_PATH) if target == "heading"
                          else (self.history, HISTORY_PATH))
            trials = book.get("trials") or []
            if not trials:
                raise RuntimeError("還沒有紀錄")
            entry = trials[-1] if seq is None else next(t for t in trials if t["seq"] == seq)
            entry["note"] = text
            core.write_json(path, book)
            return target, entry["seq"]

    def _backup_and_reset(self, stage):
        """
        只清掉指定階段：舊紀錄改名備份（檔名加時間），另一個階段的結果保留
          pidf     history.json、runs/trial_*.json、state 裡的 pods / round
          heading  heading_history.json、runs/heading_*.json、state 裡的 heading
        """
        stamp = time.strftime("%Y%m%d_%H%M%S")
        # 3-1 state 是兩個階段共用的檔案：複製一份備份，不搬走
        if os.path.exists(STATE_PATH):
            core.write_json(STATE_PATH.replace(".json", f"_{stamp}.json"), self.state)
        hist_path, prefix = ((HISTORY_PATH, "trial_") if stage == "pidf" else (HEADING_HISTORY_PATH, "heading_"))
        if os.path.exists(hist_path):
            os.replace(hist_path, hist_path.replace(".json", f"_{stamp}.json"))
        # 3-2 每輪原始資料搬到 runs_<時間>_<階段>/
        if os.path.isdir(RUNS_DIR):
            files = [f for f in os.listdir(RUNS_DIR) if f.startswith(prefix)]
            if files:
                dest = f"{RUNS_DIR}_{stamp}_{stage}"
                os.makedirs(dest, exist_ok=True)
                for f in files:
                    os.replace(os.path.join(RUNS_DIR, f), os.path.join(dest, f))

        if stage == "pidf":
            heading = self.state.get("heading")
            self.state = {"round": 0, "pods": {}}
            if heading:
                self.state["heading"] = heading
            self.history = {"meta": {"sessionStarted": time.strftime("%Y-%m-%d %H:%M:%S")}, "trials": []}
            core.write_json(HISTORY_PATH, self.history)
            self._set(round=0)
        else:
            self.state.pop("heading", None)
            self.heading_history = {"trials": []}
            core.write_json(HEADING_HISTORY_PATH, self.heading_history)
        core.write_json(STATE_PATH, self.state)

    # =====================================================================
    # 4. 主迴圈
    # =====================================================================

    def _run(self):
        stage = self.stage
        self._set(state="running", message="開始", lastError=None)
        fails = 0
        while not self.stop_flag:
            try:
                cfg = self.load_config()

                # 4-1 這個階段做完就結束（不會自動接下一個階段）
                if stage == "pidf" and self._pidf_done(cfg):
                    why = (f"第 {self.state['pidfConvergedRound']} 輪收斂" if self.state.get("pidfConvergedRound")
                           else f"跑完 {self.state['round']} 輪")
                    self._set(state="done", phase="",
                              message=f"① PIDF 完成（{why}）；要調 Heading 請到 ② 按開始")
                    return
                if stage == "heading" and not self._heading_pending(cfg):
                    hs = self.state.get("heading") or {}
                    self._set(state="done", phase="", message=f"② Heading Hold 完成（{hs.get('round', 0)} 輪）")
                    return

                # 4-2 暫停
                if self.pause_flag or self.status.get("phase") == "manual":
                    # * 已經是暫停狀態就不改訊息，保留「電壓太低」這類暫停原因
                    if self.pause_flag and self.status.get("state") != "paused":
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

                # 4-3-1 heading hold 階段：一輪 heading 測試
                if stage == "heading":
                    self._heading_round(cfg, st)
                    fails = 0
                    continue

                # 4-3-2 分階段：還沒做完 A~C 就先做下一段（每段一次測試）
                if self._staged_pending(cfg):
                    self._staged_step(cfg)
                    fails = 0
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
        # * 規則連續失敗 RULE_FAIL_LIMIT 次就暫停 RULE_COOLDOWN 次探索，避免一直重複同一個沒用的建議
        ps["candFrom"] = "perturb"
        cooldown = ps.get("ruleCooldown", 0)
        if cooldown > 0:
            ps["ruleCooldown"] = cooldown - 1
        elif self.rng.random() < float(cfg["tune"]["ruleProbability"]) and ps.get("lastSummary"):
            s = dict(ps["lastSummary"], gains=inc)
            sug = core.suggest(s, cfg)
            if sug and sug[0] != inc:
                cand = self._fine_clip(pod, sug[0], cfg)
                ps["candidate"], ps["candFrom"] = cand, "rule"
                return cand, "explore", "規則：" + sug[1]
        cand, how = self._perturb(inc, ps["sigma"], cfg)
        cand = self._fine_clip(pod, cand, cfg)
        ps["candidate"] = cand
        if how.startswith("大跳"):
            ps["jumps"] = ps.get("jumps", 0) + 1
        suffix = f"（規則暫停中，剩 {ps['ruleCooldown']} 次）" if cooldown > 0 else ""
        return cand, "explore", f"{how} σ={ps['sigma']:.2f}{suffix}"

    def _perturb(self, gains, sigma, cfg):
        """
        回傳 (新增益, 說明)。三種擾動（kP、kD 都要調時）：
          35%  P、D 等比例    kP、kD 乘同一個倍數 → D/P 比例不變
          25%  改 D/P 比例    kP 不動，只改 kD / kP
          40%  單軸           隨機改 1~2 個參數（原本的做法）
        * 分數好的區域是一條斜的谷底（kP 加大時 kD 要等比例加大），
        *   只改單一參數會掉出谷底而被拒絕，所以加上沿谷底走的「等比例」擾動
        單軸用對數空間：x' = exp(log(x + c) + N(0, σ)) − c，c = 範圍的 5%
        """
        tune = cfg["tune"]
        enabled = [p for p in core.PARAMS if tune["params"].get(p)]
        new = dict(gains)
        if not enabled:
            return new, "不擾動"

        # 5-1 大跳 / P、D 等比例 / 改 D/P 比例
        if tune["params"].get("kP") and tune["params"].get("kD"):
            r = self.rng.random()
            # * 分階段的微調從公式值開始，已經在好區域附近，不需要大跳
            jump_prob = 0.0 if self._fine_tuning() else JUMP_PROB
            if r < jump_prob:
                lo, hi = tune["bounds"]["kP"]
                new["kP"] = math.exp(self.rng.uniform(math.log(max(lo, 1e-3)), math.log(hi)))
                ratio = math.exp(self.rng.uniform(math.log(JUMP_RATIO[0]), math.log(JUMP_RATIO[1])))
                new["kD"] = ratio * new["kP"]
                return core.clip_gains(new, cfg), f"大跳 P={new['kP']:.2f}、D/P={ratio:.3f}"
            r = (r - jump_prob) / (1.0 - jump_prob)
            if r < 0.35:
                f = math.exp(self.rng.gauss(0.0, SCALE_SIGMA_MULT * max(sigma, SCALE_SIGMA_MIN)))
                new["kP"], new["kD"] = new["kP"] * f, new["kD"] * f
                return core.clip_gains(new, cfg), f"P、D 等比例 ×{f:.2f}"
            if r < 0.60:
                c_ratio = 0.01   # 讓 kD = 0 時也能長出 D（D/P 比例的平移量）
                ratio = new["kD"] / max(new["kP"], 1e-6)
                ratio = max(0.0, math.exp(math.log(ratio + c_ratio) + self.rng.gauss(0.0, sigma)) - c_ratio)
                new["kD"] = ratio * new["kP"]
                return core.clip_gains(new, cfg), f"改 D/P 比例 → {ratio:.3f}"

        # 5-2 單軸
        k = 1 if (len(enabled) == 1 or self.rng.random() < 0.6) else 2
        picked = self.rng.sample(enabled, k)
        for p in picked:
            lo, hi = tune["bounds"][p]
            c = max(0.05 * (hi - lo), 1e-4)
            new[p] = math.exp(math.log(new[p] + c) + self.rng.gauss(0.0, sigma)) - c
        return core.clip_gains(new, cfg), "隨機改 " + "、".join(picked)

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
                    # 5-2 規則失敗計數：連續失敗太多次就暫停規則
                    if ps.get("candFrom") == "rule":
                        if accepted:
                            ps["ruleFails"] = 0
                        else:
                            ps["ruleFails"] = ps.get("ruleFails", 0) + 1
                            if ps["ruleFails"] >= RULE_FAIL_LIMIT:
                                ps["ruleFails"], ps["ruleCooldown"] = 0, RULE_COOLDOWN
                                s["reason"] += f" → 規則連續失敗，暫停 {RULE_COOLDOWN} 次"

                # 5-3 規則建議要看「目前最佳」的表現，所以只在測的是目前最佳時記下來
                if all(abs(s["gains"][k] - ps["incumbent"][k]) < 1e-6 for k in core.PARAMS):
                    ps["lastSummary"] = {k: s[k] for k in (
                        "overshootPct", "bigOscCount", "bigSettleSec", "bigSatFrac", "smallSseDeg", "chatterHz")}

                s["accepted"] = accepted
                s["incumbentAfter"] = {"gains": ps["incumbent"], "cost": mean(ps["incCosts"]),
                                       "samples": len(ps["incCosts"]), "sigma": ps["sigma"]}

            self.state["round"] += 1
            entry["round"] = self.state["round"]
            self.status["round"] = self.state["round"]
            if self.state.get("pidfConvergedRound") is None and self._pidf_converged(cfg):
                self.state["pidfConvergedRound"] = self.state["round"]
            core.write_json(STATE_PATH, self.state)
            core.write_json(HISTORY_PATH, self.history)

    # =====================================================================
    # 5-5 分階段：斜坡 / 繼電器 / 公式
    # =====================================================================

    def _fine_tuning(self):
        return (self.state.get("staged") or {}).get("step") == "fine"

    def _min_jumps(self):
        return 0 if self._fine_tuning() else MIN_JUMPS

    def _staged_pending(self, cfg):
        """
        要不要先做 A~C：方法是 staged，且（已經開始分階段但還沒到微調，或是全新的一輪）
        * 舊的 search 紀錄「接著跑」時 round > 0 且沒有 staged，不會重做
        """
        if cfg["staged"]["method"] != "staged":
            return False
        sg = self.state.get("staged")
        if sg is not None:
            return sg.get("step") != "fine"
        return self.state.get("round", 0) == 0

    def _staged_step(self, cfg):
        """做下一段：ramp → relay → 公式（進入 fine）"""
        sgc = cfg["staged"]
        sg = self.state.setdefault("staged", {"step": "ramp"})
        abort = lambda: self.stop_flag
        prog = lambda p: self._set(progress=p)

        # 5-5-1 A 斜坡：量起動功率 → kF
        if sg["step"] == "ramp":
            self._set(state="running", phase="trial", progress=0.0, message="A 斜坡：量每顆 pod 開始轉動的功率（kF）")
            result = self.robot.run_podtest({
                "type": "ramp", "ratePerSec": float(sgc["rampRatePerSec"]),
                "maxPower": float(sgc["rampMaxPower"]), "moveDeg": float(sgc["rampMoveDeg"])},
                on_progress=prog, should_abort=abort)
            self._check_fault(result)
            ramp = core.analyze_ramp(result, float(sgc["kFScale"]))
            missing = [p for p in core.PODS if ramp[p]["kF"] is None]
            if missing:
                raise core.RobotError("斜坡到最大功率還有 pod 沒轉動：" + "、".join(missing)
                                      + "（檢查伺服接線，或在設定加大斜坡最大功率）")
            self._save_run("trial_staged_ramp.json", result)
            with self.lock:
                sg.update(step="relay", ramp=ramp)
                core.write_json(STATE_PATH, self.state)
            return

        # 5-5-2 B 繼電器：量 Ku、Tu
        if sg["step"] == "relay":
            self._set(state="running", phase="trial", progress=0.0, message="B 繼電器：讓 pod 小幅振盪，量 Ku 和 Tu")
            settle = 1.0
            bias = {p: sg["ramp"][p]["kF"] for p in core.PODS}
            result = self.robot.run_podtest({
                "type": "relay", "amplitude": float(sgc["relayAmplitude"]),
                "hysteresisDeg": float(sgc["relayHysteresisDeg"]), "durationSec": float(sgc["relaySec"]),
                "settleSec": settle, "centerDeg": 0.0, "biasPower": bias},
                on_progress=prog, should_abort=abort)
            self._check_fault(result)
            relay = core.analyze_relay(result, float(sgc["relayAmplitude"]), float(sgc["relayHysteresisDeg"]),
                                       0.0, settle + 0.3)
            bad = [p for p in core.PODS if relay[p]["Ku"] is None]
            if bad:
                raise core.RobotError("繼電器測試量不到振盪：" + "、".join(bad) + "（在設定加大繼電器功率或時間）")
            self._save_run("trial_staged_relay.json", result)
            with self.lock:
                sg.update(step="formula", relay=relay)
                core.write_json(STATE_PATH, self.state)
            return

        # 5-5-3 C 公式：算 kP、kD，送到機器，當作微調起點
        rule = sgc["rule"]
        formula = {}
        for p in core.PODS:
            r = sg["relay"][p]
            formula[p] = core.gains_from_rule(r["Ku"], r["TuSec"], rule, sg["ramp"][p]["kF"], cfg)
        active = {p: g for p, g in formula.items() if not cfg["pods"].get(p, {}).get("lock")}
        if active:
            self.robot.set_gains(active)
        with self.lock:
            sg.update(step="fine", rule=rule, ruleLabel=core.TUNING_RULES[rule]["label"], formula=formula)
            pods = self.state.setdefault("pods", {})
            for p, g in active.items():
                pods[p] = {"incumbent": g, "incCosts": [], "sigma": float(sgc["fineSigma"]), "mode": "explore",
                           "prev": None, "candidate": None, "accepts": 0, "tries": 0}
            core.write_json(STATE_PATH, self.state)
        self._set(message=f"C 公式（{core.TUNING_RULES[rule]['label']}）算好了，開始 D 微調")

    @staticmethod
    def _check_fault(result):
        if result.get("fault"):
            raise core.RobotError(f"測試中途停止：{result['fault']}（檢查編碼器接線）")

    def _fine_clip(self, pod, gains, cfg):
        """
        D 微調時把 kP、kD、kF 夾在公式值的 FINE_BOX 倍數內（再夾 config 範圍）
        * 公式值是量測算出來的，微調只修正它；不讓搜尋跑到幾倍以外、讓實機行為變很奇怪的值
        """
        formula = ((self.state.get("staged") or {}).get("formula") or {}).get(pod)
        if not self._fine_tuning() or not formula:
            return gains
        out = dict(gains)
        for p, (lo, hi) in FINE_BOX.items():
            if formula[p] > 0:
                out[p] = min(max(out[p], formula[p] * lo), formula[p] * hi)
        return core.clip_gains(out, cfg)

    def _save_run(self, name, result):
        os.makedirs(RUNS_DIR, exist_ok=True)
        core.write_json(os.path.join(RUNS_DIR, name), result)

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

    # =====================================================================
    # 7. Heading hold 階段
    # =====================================================================

    # ---------------------------------------------------------------------
    # 7-1 什麼時候進入 / 結束
    # ---------------------------------------------------------------------

    def _pidf_converged(self, cfg):
        """每顆沒鎖定的 pod 步長都 ≤ convergeSigma、在探索模式、至少量過 3 次、大跳試過 MIN_JUMPS 次，且輪數夠"""
        tune = cfg["tune"]
        if self.state["round"] < int(tune["convergeMinRounds"]):
            return False
        pods = self.state.get("pods", {})
        active = [p for p in core.PODS if not cfg["pods"].get(p, {}).get("lock")]
        if not active or any(p not in pods for p in active):
            return False
        return all(pods[p]["sigma"] <= float(tune["convergeSigma"]) and pods[p]["mode"] == "explore"
                   and len(pods[p]["incCosts"]) >= 3 and pods[p].get("jumps", 0) >= self._min_jumps() for p in active)

    def _pidf_done(self, cfg):
        return (self.state["round"] >= int(cfg["rounds"])
                or self.state.get("pidfConvergedRound") is not None)

    def _heading_pending(self, cfg):
        hs = self.state.get("heading") or {}
        return hs.get("round", 0) < int(cfg["heading"]["rounds"])

    # ---------------------------------------------------------------------
    # 7-2 一輪
    # ---------------------------------------------------------------------

    def _heading_round(self, cfg, st):
        h = cfg["heading"]
        if not st.get("headingHold"):
            raise core.RobotError("機器的 OpMode 太舊，沒有 heading hold 測試（請更新 PidfLiveTuner）")
        if st.get("gyro") == "NONE":
            self.pause_flag = True
            self._set(state="paused", message="機器沒有陀螺儀，無法測 heading hold（已暫停）")
            return
        hs = self._ensure_heading(st["headingHold"]["kP"], cfg)

        # 7-2-1 先把四顆 pod 設成 PIDF 目前最佳（機器重開過也不會用到舊值）
        best = {p: ps["incumbent"] for p, ps in self.state.get("pods", {}).items()}
        if best:
            self.robot.set_gains(best)

        # 7-2-2 決定這輪的 kP
        kp, role, why = self._heading_choose(hs, cfg)
        self._set(state="running", phase="heading",
                  message=f"Heading hold 第 {hs['round'] + 1} / {int(h['rounds'])} 輪（kP={kp:g}，{why}）")
        self.robot.set_heading_gains({"kP": kp})
        time.sleep(0.15)   # 等機器主迴圈套用

        # 7-2-3 跑測試、分析、紀錄、更新
        events = hd.make_events(h, self.rng)
        self._set(progress=0.0)
        result = self.robot.run_heading_trial(events, float(h["settleSec"]),
                                              on_progress=lambda p: self._set(progress=p),
                                              should_abort=lambda: self.stop_flag)
        summary = hd.analyze_heading_trial(result, cfg)
        entry = self._heading_record(result, summary, role, why)
        self._heading_update(hs, entry, cfg)

    def _ensure_heading(self, robot_kp, cfg):
        h = cfg["heading"]
        hs = self.state.get("heading")
        if not hs:
            hs = {"round": 0, "incumbent": hd.clip_kp(robot_kp, h["kPBounds"]), "incCosts": [],
                  "sigma": float(h["initialSigma"]), "mode": "explore", "prev": None,
                  "accepts": 0, "tries": 0, "lastSummary": None, "suggestHistory": []}
            self.state["heading"] = hs
        return hs

    def _heading_choose(self, hs, cfg):
        """回傳 (kP, 角色, 理由)；策略同 PIDF 的 _choose"""
        h = cfg["heading"]
        inc = hs["incumbent"]
        hs["candidate"] = None
        if not hs["incCosts"]:
            return inc, "retest", "先量目前最佳"
        if hs["mode"] == "confirm":
            return inc, "confirm", "確認新值"
        if (hs["round"] + 1) % int(h["retestEvery"]) == 0:
            return inc, "retest", "定期重測"
        if self.rng.random() < float(h["ruleProbability"]):
            sug = hd.suggest_kp(hs.get("lastSummary"), inc, h["kPBounds"])
            if sug and abs(sug[0] - inc) > 1e-6:
                hs["candidate"] = sug[0]
                return sug[0], "explore", "規則：" + sug[1]
        cand = hd.clip_kp(math.exp(math.log(inc) + self.rng.gauss(0.0, hs["sigma"])), h["kPBounds"])
        hs["candidate"] = cand
        return cand, "explore", f"隨機擾動 σ={hs['sigma']:.2f}"

    def _heading_update(self, hs, entry, cfg):
        """依這輪結果更新 incumbent 與步長（同 PIDF 的 _update_pods，只有一個參數）"""
        h = cfg["heading"]
        margin = float(h["acceptMarginPct"]) / 100.0
        cost, role, kp = entry["cost"], entry["role"], entry["kP"]
        accepted = None
        with self.lock:
            if cost is not None:
                if role == "retest":
                    hs["incCosts"] = (hs["incCosts"] + [cost])[-KEEP_COSTS:]
                elif role == "confirm":
                    hs["incCosts"].append(cost)
                    prev = hs.get("prev")
                    if prev and mean(hs["incCosts"]) > mean(prev["incCosts"]):
                        hs["incumbent"], hs["incCosts"] = prev["incumbent"], prev["incCosts"]
                        hs["sigma"] = max(SIGMA_MIN, hs["sigma"] * SIGMA_DOWN)
                        accepted = False
                        entry["reason"] += " → 平均後較差，退回"
                    else:
                        accepted = True
                        entry["reason"] += " → 確認保留"
                    hs["mode"], hs["prev"] = "explore", None
                elif role == "explore":
                    hs["tries"] += 1
                    inc_mean = mean(hs["incCosts"])
                    if inc_mean is not None and cost < inc_mean * (1.0 - margin):
                        hs["prev"] = {"incumbent": hs["incumbent"], "incCosts": hs["incCosts"]}
                        hs["incumbent"], hs["incCosts"] = kp, [cost]
                        hs["mode"] = "confirm"
                        hs["accepts"] += 1
                        hs["sigma"] = min(SIGMA_MAX, hs["sigma"] * SIGMA_UP)
                        accepted = True
                    else:
                        hs["sigma"] = max(SIGMA_MIN, hs["sigma"] * SIGMA_DOWN)
                        accepted = False

            # 7-3 規則建議與 Tolerance / Delay 建議值只看「目前最佳」的表現
            if abs(kp - hs["incumbent"]) < 1e-6:
                hs["lastSummary"] = entry["summary"]
                hs["suggestHistory"] = (hs["suggestHistory"] + [entry["suggest"]])[-KEEP_COSTS:]

            entry["accepted"] = accepted
            entry["incumbentAfter"] = {"kP": hs["incumbent"], "cost": mean(hs["incCosts"]),
                                       "samples": len(hs["incCosts"]), "sigma": hs["sigma"]}
            hs["round"] += 1
            core.write_json(STATE_PATH, self.state)
            core.write_json(HEADING_HISTORY_PATH, self.heading_history)

    # ---------------------------------------------------------------------
    # 7-4 紀錄 / 對外顯示
    # ---------------------------------------------------------------------

    def _heading_record(self, result, summary, role, why):
        with self.lock:
            trials = self.heading_history.setdefault("trials", [])
            seq = (trials[-1]["seq"] + 1) if trials else 1
            os.makedirs(RUNS_DIR, exist_ok=True)
            run_name = f"runs/heading_{seq:04d}.json"
            core.write_json(os.path.join(HERE, run_name), {"result": result, "summary": summary})
            brief = {k: v for k, v in summary.items() if k not in ("steps", "releases", "suggest", "gains")}
            entry = {"seq": seq, "time": time.strftime("%H:%M:%S"), "kP": summary["kP"],
                     "cost": summary["cost"], "role": role, "reason": why, "accepted": None,
                     "voltage": result.get("voltageStart"), "file": run_name,
                     "issues": summary["issues"], "suggest": summary["suggest"], "summary": brief}
            trials.append(entry)
            core.write_json(HEADING_HISTORY_PATH, self.heading_history)
            return entry

    def _heading_public(self):
        hs = self.state.get("heading")
        if not hs:
            return None
        cfg = self.load_config()
        return {"round": hs["round"], "plannedRounds": int(cfg["heading"]["rounds"]),
                "incumbent": hs["incumbent"], "incCost": mean(hs["incCosts"]),
                "incSamples": len(hs["incCosts"]), "sigma": hs["sigma"], "mode": hs["mode"],
                "accepts": hs["accepts"], "tries": hs["tries"],
                "issues": (hs.get("lastSummary") or {}).get("issues"),
                "suggest": _median_suggest(hs.get("suggestHistory") or []),
                "last": (self.heading_history.get("trials") or [None])[-1]}


def _median_suggest(history):
    """多次「目前最佳」測試的建議值取中位數"""
    out = {}
    for key in ("toleranceDeg", "delaySec"):
        vals = sorted(s[key][0] for s in history if s.get(key))
        if vals:
            reason = next(s[key][1] for s in reversed(history) if s.get(key))
            out[key] = {"value": vals[len(vals) // 2], "reason": reason, "samples": len(vals)}
    return out
