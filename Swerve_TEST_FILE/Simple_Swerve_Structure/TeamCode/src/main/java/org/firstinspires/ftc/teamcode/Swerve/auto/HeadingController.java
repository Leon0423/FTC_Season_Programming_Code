package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.trajectory.TrapezoidProfile;

/**
 * 朝向控制器（計畫共用規則 A）：梯形 profile + 連續朝向 + setpoint 速度前饋
 *
 *   omega = setpoint.velocity（前饋，L5）+ kPTheta × (setpoint.position − 連續朝向)
 *         + kFTheta × sign(goal − 連續朝向)（F 項，仿照 Pedro；死區內不加）
 *
 *   - 跟 ProfiledPIDController.calculate() 同一套數學（每圈用上一個 setpoint 當起點、
 *   - 建新的 TrapezoidProfile 再往前走一個週期），差別只在「週期」：
 *   - ProfiledPIDController 用 System.nanoTime() 量上一圈週期，DesktopSim 不能快轉、
 *   - 單元測試結果也會隨電腦速度改變；這裡改用呼叫端傳進來的 dt 步進，
 *   - 結果只跟輸入有關（deterministic），DesktopSim 可以快轉、可以重現。
 *
 *   注意：不能直接拿已 wrap 的朝向當 measurement：跨過 180° 時從 +π 跳到 −π，誤差瞬間變 2π，
 *   注意：所以內部維持一個「連續朝向」（每圈只加上 wrap 後的變化量）。
 *   注意：目標只在 start() / retarget() 展開一次（L6），每圈重新展開的話，
 *   注意：誤差接近 180° 時可能換到另一邊，車子半路反轉。
 *
 * 單位：角度 rad、角速度 rad/s、時間 s。
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 開始 / 換目標
 *   4. 每圈計算
 *   5. 讀取狀態
 */
public final class HeadingController {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 調參值（每圈直接讀，調參工具改了立即生效）
    private final AutoGains gains;

    // 1-2 連續朝向（不 wrap，可超過 ±π）
    private double continuousHeadingRad = 0.0;
    private double lastHeadingRad = 0.0;

    // 1-3 目標（連續朝向座標，只展開一次）與 profile 的 setpoint
    private double goalRad = 0.0;
    private TrapezoidProfile.State setpoint = new TrapezoidProfile.State(0.0, 0.0);

    // 1-4 狀態
    private boolean started = false;
    private boolean startPending = false;      // retarget() 在 start() 之前被呼叫：等下一圈用量到的朝向 start
    private double pendingTargetRad = 0.0;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public HeadingController(AutoGains gains) {
        if (gains == null) {
            throw new IllegalArgumentException("gains 不可為 null");
        }
        this.gains = gains;
    }

    // =====================================================================
    // 3. 開始 / 換目標
    // =====================================================================

    /**
     * 每段開始時呼叫一次：連續朝向從目前朝向開始，目標只展開一次（走最短邊）
     *
     * @param headingRad 目前朝向（可以是已 wrap 的值），單位 rad
     * @param targetRad  目標朝向（可以是已 wrap 的值），單位 rad
     */
    public void start(double headingRad, double targetRad) {
        // 3-1 連續朝向從目前朝向開始
        continuousHeadingRad = headingRad;
        lastHeadingRad = headingRad;
        // 3-2 目標只展開一次；之後整段都用這個 goal
        goalRad = continuousHeadingRad + AutoMath.angleWrapRad(targetRad - continuousHeadingRad);
        // 3-3 profile 從目前朝向、角速度 0 開始
        setpoint = new TrapezoidProfile.State(continuousHeadingRad, 0.0);
        started = true;
        startPending = false;
    }

    /**
     * 換目標但不 reset：保留連續朝向與 setpoint（位置與速度），角速度不會斷層（曲線交接用，L9）
     *
     *   - 新目標跟目前 goal 是同一個角度（曲線交接 DriveToPose 的情況）→ goal 完全不動，
     *   - 避免車頭還落後很多時重新展開換到另一邊（L6）。
     *   - 不同角度 → 從目前連續朝向重新展開一次（走最短邊）。
     *   注意：還沒 start() 過時不知道目前朝向，改成下一圈 calculate() 用量到的朝向 start()
     */
    public void retarget(double targetRad) {
        if (!started) {
            startPending = true;
            pendingTargetRad = targetRad;
            return;
        }
        if (Math.abs(AutoMath.angleWrapRad(targetRad - goalRad)) < 1e-9) {
            return;
        }
        goalRad = continuousHeadingRad + AutoMath.angleWrapRad(targetRad - continuousHeadingRad);
    }

    // =====================================================================
    // 4. 每圈計算
    // =====================================================================

    /**
     * @param headingRad 目前朝向（可以是已 wrap 的值），單位 rad
     * @param dtSec      距離上一圈的時間，單位 s（限制在 [0, kMaxControlDtSec]）
     * @return 角速度命令，單位 rad/s（逆時針為正）
     */
    public double calculate(double headingRad, double dtSec) {
        // 4-1 還沒開始：retarget() 先呼叫的話，用這圈量到的朝向開始
        if (startPending) {
            start(headingRad, pendingTargetRad);
        }
        if (!started) {
            return 0.0;
        }
        double dtClampedSec = AutoMath.clampDtSec(dtSec);

        // 4-2 連續朝向：跨過 ±π 時不會跳 2π，profile 的 setpoint 才不會突然差一整圈
        continuousHeadingRad += AutoMath.angleWrapRad(headingRad - lastHeadingRad);
        lastHeadingRad = headingRad;

        // 4-3 profile 往前走 dt（跟 ProfiledPIDController.calculate 同樣的數學，週期改用 dt）
        TrapezoidProfile.Constraints constraints = new TrapezoidProfile.Constraints(
                Math.max(1e-6, gains.maxOmegaRadPerSec),
                Math.max(1e-6, gains.maxAlphaRadPerSec2));
        TrapezoidProfile profile = new TrapezoidProfile(
                constraints, new TrapezoidProfile.State(goalRad, 0.0), setpoint);
        TrapezoidProfile.State next = profile.calculate(dtClampedSec);
        // * 複製一份：calculate() 走完時會回傳 profile 內部物件
        setpoint = new TrapezoidProfile.State(next.position, next.velocity);

        // 4-4 到達：誤差在死區內，而且 profile 已經走到 goal → 輸出 0
        // * 用死區（headingDeadbandRad）不用到點容許（headingToleranceRad），車頭才會繼續收斂，不會停在容許邊緣
        double goalErrorRad = goalRad - continuousHeadingRad;
        boolean inDeadband = Math.abs(goalErrorRad) < gains.headingDeadbandRad;
        if (isProfileDone() && inDeadband) {
            return 0.0;
        }

        // 4-5 setpoint 速度前饋 + P 追 setpoint 位置（L5：沒有前饋時轉動會落後 ω / kP）
        double omegaRadPerSec = setpoint.velocity + gains.kPTheta * (setpoint.position - continuousHeadingRad);

        // 4-6 F 項（仿照 Pedro heading PIDF）：kF × sign(目標 − 目前)，推過靜摩擦
        // * 用「到 goal 的誤差」決定方向（不是到 setpoint），轉動途中方向不會來回翻
        // * 死區內不加：profile 還在走時也可能在死區內，這時只留 P / 前饋
        if (!inDeadband) {
            omegaRadPerSec += Math.max(0.0, gains.kFThetaRadPerSec) * Math.signum(goalErrorRad);
        }
        return omegaRadPerSec;
    }

    /** profile 已經走到 goal（setpoint 位置 = goal、速度 = 0）；還沒開始時為 false */
    public boolean isProfileDone() {
        return started
                && Math.abs(goalRad - setpoint.position) < 1e-6
                && Math.abs(setpoint.velocity) < 1e-6;
    }

    // =====================================================================
    // 5. 讀取狀態
    // =====================================================================

    /** 目標 − 連續朝向，單位 rad（不 wrap；還沒開始時為 0） */
    public double getErrorRad() {
        return started ? goalRad - continuousHeadingRad : 0.0;
    }

    /** 目標（連續朝向座標，可能超過 ±π），單位 rad */
    public double getGoalRad() {
        return goalRad;
    }

    /** profile 目前的 setpoint 位置（連續朝向座標），單位 rad */
    public double getSetpointRad() {
        return setpoint.position;
    }

    /** profile 目前的 setpoint 速度，單位 rad/s */
    public double getSetpointVelocityRadPerSec() {
        return setpoint.velocity;
    }

    /** 連續朝向（不 wrap），單位 rad */
    public double getContinuousHeadingRad() {
        return continuousHeadingRad;
    }

    public boolean isStarted() {
        return started;
    }
}
