package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.command.CommandBase;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;

/**
 * 曲線 Command（計畫 2-3）：把 CurveFollower 包成 SolversLib CommandBase
 *
 *   結構跟 DriveToPoseCommand 相同（計畫 1-8），只是控制器換成 CurveFollower：
 *     initialize() setPath()：s 歸 0、朝向控制器下一圈用量到的朝向重新 start；reset Pinpoint 檢查、重設 dt 計時
 *     execute()    Pinpoint 檢查（規則 C）→ 算速度 → swerve.drive(vx, vy, omega, true, dt)
 *     isFinished() atTarget()（已交接 DriveToPose 且停滿 settleTimeSec 或尾端逾時），或 Pinpoint 掉線
 *     end()        stopModules()
 *   - 剩餘 < curveHandoffMeters 時 CurveFollower 內部自己交接給 DriveToPose 停穩（速度、角速度連續）
 *   - dt 用 System.nanoTime() 量（Command 是硬體層；純計算類別只吃 dt，不讀時鐘）
 *
 * 用法：跟 DriveToPoseCommand 相同（用法 A / 用法 B 與注意事項見該類別的說明）
 *
 * 單位：位置 m、角度 rad、速度 m/s、時間 s。
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 生命週期（initialize / execute / isFinished / end）
 *   4. 中止狀態（Pinpoint 掉線）
 *   5. Telemetry 用 getter
 *   6. 工具方法（dt 計時）
 */
// ! 用法 A（CommandOpMode）時 swerve.periodic() 由 CommandScheduler 呼叫，OpMode 迴圈不要再呼叫一次
// ! Pinpoint 掉線時這個 Command 只會自己結束；要停整個 group，外層檢查 wasAborted() 後呼叫
// ! CommandScheduler.getInstance().cancelAll()（下一個動作 Command 也要先檢查 wasAborted()）
public class FollowCurveCommand extends CommandBase {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 底盤與控制器
    private final SwerveSubsystem swerve;
    private final CurveFollower follower;
    private final PinpointWatchdog watchdog = new PinpointWatchdog(AutoConstants.kPinpointFaultSamples);

    // 1-2 這段的路徑
    private final BezierCurve curve;
    private final double endHeadingRad;       // 終點車頭角度，單位 rad
    private final double maxSpeedMps;         // 這段的速度上限，單位 m/s

    // 1-3 dt 計時（System.nanoTime）
    private long lastNanos = 0L;
    private double lastDtSec = 0.0;           // 上一圈的 dt，單位 s（還沒 clamp）

    // 1-4 中止狀態與最後輸出
    private boolean aborted = false;
    private String abortReason = "";
    private FieldSpeeds lastOutput = FieldSpeeds.zero();

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /**
     * @param swerve        底盤
     * @param curve         這段曲線（起點應該是上一段終點，PathBuilder 會自動接上）
     * @param endHeadingRad 終點車頭角度，單位 rad（整段慢慢轉過去）
     * @param maxSpeedMps   這段的速度上限，單位 m/s
     * @param gains         調參值（多個 Command 可以共用同一份）
     */
    public FollowCurveCommand(SwerveSubsystem swerve, BezierCurve curve, double endHeadingRad,
                              double maxSpeedMps, AutoGains gains) {
        if (swerve == null || curve == null || gains == null) {
            throw new IllegalArgumentException("swerve / curve / gains 不可為 null");
        }
        this.swerve = swerve;
        this.follower = new CurveFollower(gains);
        this.curve = curve;
        this.endHeadingRad = endHeadingRad;
        this.maxSpeedMps = maxSpeedMps;
        addRequirements(swerve);
    }

    /** 用 Constants.AutoConstants 的預設調參值 */
    public FollowCurveCommand(SwerveSubsystem swerve, BezierCurve curve, double endHeadingRad, double maxSpeedMps) {
        this(swerve, curve, endHeadingRad, maxSpeedMps, AutoGains.defaults());
    }

    // =====================================================================
    // 3. 生命週期
    // =====================================================================

    @Override
    public void initialize() {
        // 3-1 設路徑：s = 0、尚未交接；朝向控制器下一圈用量到的朝向重新 start（目標只展開一次）
        follower.setPath(curve, endHeadingRad, maxSpeedMps);

        // 3-2 Pinpoint 檢查與中止狀態歸零
        watchdog.reset();
        aborted = false;
        abortReason = "";
        lastOutput = FieldSpeeds.zero();

        // 3-3 dt 計時從現在開始
        lastNanos = System.nanoTime();
        lastDtSec = 0.0;
    }

    @Override
    public void execute() {
        // 3-4 已中止：不再輸出
        if (aborted) {
            swerve.stopModules();
            return;
        }

        // 3-5 這圈的 dt（clamp 到 [0, kMaxControlDtSec]，控制器與 drive() 的邊轉邊走補償用同一個值）
        double dtSec = AutoMath.clampDtSec(nextDtSec());

        // 3-6 規則 C：連續 N 圈不是 READY 才判定掉線
        // * 未達 N 圈之前這圈照常輸出（位置是上一圈的值，最多延遲幾十 ms）
        if (watchdog.update(swerve.isPinpointReady())) {
            abort();
            return;
        }

        // 3-7 算速度 → 場地座標輸出（邊轉邊走補償用 dt）
        lastOutput = follower.calculate(swerve.getPose(), dtSec);
        swerve.drive(lastOutput.vxMps, lastOutput.vyMps, lastOutput.omegaRadPerSec, true, dtSec);
    }

    @Override
    public boolean isFinished() {
        return aborted || follower.atTarget();
    }

    @Override
    public void end(boolean interrupted) {
        swerve.stopModules();
        lastOutput = FieldSpeeds.zero();
    }

    // =====================================================================
    // 4. 中止狀態（Pinpoint 掉線）
    // =====================================================================

    /** true = Pinpoint 掉線而中止（外層要停整個 Auto / cancelAll） */
    public boolean wasAborted() {
        return aborted;
    }

    /** 中止原因（含 Pinpoint 狀態）；沒中止時為空字串 */
    public String getAbortReason() {
        return abortReason;
    }

    /** 判定掉線：停車並記下原因 */
    private void abort() {
        aborted = true;
        abortReason = "Pinpoint 掉線：狀態 = " + swerve.getPinpointStatus() + "，Auto 已停止";
        swerve.stopModules();
        lastOutput = FieldSpeeds.zero();
    }

    // =====================================================================
    // 5. Telemetry 用 getter
    // =====================================================================

    public CurveFollower getFollower() {
        return follower;
    }

    public PinpointWatchdog getWatchdog() {
        return watchdog;
    }

    public BezierCurve getCurve() {
        return curve;
    }

    /** 終點車頭角度，單位 rad */
    public double getEndHeadingRad() {
        return endHeadingRad;
    }

    public double getMaxSpeedMps() {
        return maxSpeedMps;
    }

    /** 最後一圈的輸出（場地座標）；中止 / 結束後為 0 */
    public FieldSpeeds getLastOutput() {
        return lastOutput;
    }

    /** 上一圈量到的 dt，單位 s（還沒 clamp） */
    public double getLastDtSec() {
        return lastDtSec;
    }

    /** 沿曲線的進度 s，單位 m */
    public double getProgressMeters() {
        return follower.getProgressMeters();
    }

    /** 曲線總長，單位 m */
    public double getLengthMeters() {
        return curve.getLengthMeters();
    }

    /** true = 已交接給內部 DriveToPose 停穩 */
    public boolean isHandedOff() {
        return follower.isHandedOff();
    }

    /** 有號偏離（車子在曲線左邊為正），單位 m */
    public double getCrossTrackErrorMeters() {
        return follower.getCrossTrackErrorMeters();
    }

    /** 到終點的距離，單位 m：交接前 = 沿曲線剩餘距離；交接後 = DriveToPose 的直線距離 */
    public double getDistanceErrorMeters() {
        return follower.isHandedOff()
                ? follower.getDriveToPose().getDistanceErrorMeters()
                : follower.getRemainingMeters();
    }

    /** 朝向誤差（目標 − 連續朝向），單位 rad；交接前後都是同一個朝向控制器 */
    public double getHeadingErrorRad() {
        return follower.getDriveToPose().getHeadingController().getErrorRad();
    }

    // =====================================================================
    // 6. 工具方法（dt 計時）
    // =====================================================================

    /** 距離上一圈的時間，單位 s（還沒 clamp） */
    private double nextDtSec() {
        long nowNanos = System.nanoTime();
        lastDtSec = (nowNanos - lastNanos) / 1e9;
        lastNanos = nowNanos;
        return lastDtSec;
    }
}
