package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.command.CommandBase;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;

/**
 * 點對點 Command（計畫 1-8）：把 DriveToPoseController 包成 SolversLib CommandBase
 *
 *   純計算的 DriveToPoseController 不變，這層只負責「硬體」：
 *     initialize() 設目標與速度上限（朝向控制器下一圈用量到的朝向重新 start）、reset Pinpoint 檢查、重設 dt 計時
 *     execute()    Pinpoint 檢查（規則 C）→ 算速度 → swerve.drive(vx, vy, omega, true, dt)
 *     isFinished() atTarget()（停滿 settleTimeSec 或尾端逾時），或 Pinpoint 掉線
 *     end()        stopModules()
 *   - dt 用 System.nanoTime() 量（Command 是硬體層；純計算類別只吃 dt，不讀時鐘）
 *
 * 用法 A：CommandOpMode（交給 CommandScheduler）
 * <pre>
 *   DriveToPoseCommand driveCmd = new DriveToPoseCommand(swerve, poseA, 0.5, gains);
 *   SequentialCommandGroup auto = new SequentialCommandGroup(
 *           new InstantCommand(() -> swerve.resetOdometry(startPose)),
 *           driveCmd,
 *           new InstantCommand(() -> { if (!driveCmd.wasAborted()) claw.open(); }),  // 動作 Command
 *           new FollowCurveCommand(swerve, curve, endHeadingRad, 0.4, gains),
 *           new InstantCommand(swerve::stopModules));
 *   schedule(auto);
 *
 *   // run() 迴圈裡：Pinpoint 掉線就停整個 group
 *   if (driveCmd.wasAborted()) CommandScheduler.getInstance().cancelAll();
 * </pre>
 *   注意：用法 A 時 swerve.periodic() 由 CommandScheduler 呼叫（見類別宣告上方的 ! 註解）
 *
 * 用法 B：LinearOpMode 狀態機（Swerve_PoseAuto 的寫法）
 * <pre>
 *   swerve.periodic();                 // 用法 B 要自己呼叫，而且每圈只呼叫一次
 *   if (!started) { cmd.initialize(); started = true; }
 *   cmd.execute();
 *   if (cmd.isFinished()) cmd.end(cmd.wasAborted());
 * </pre>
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
// ! （重複呼叫會讓 Pinpoint 一圈讀兩次、輪子里程計算兩次）
// ! Pinpoint 掉線時這個 Command 只會自己結束；要停整個 group，外層檢查 wasAborted() 後呼叫
// ! CommandScheduler.getInstance().cancelAll()，不然 SequentialCommandGroup 會接著跑下一段
// ! SequentialCommandGroup 在這段結束的「同一圈」就會 initialize() 下一個 Command，
// ! 下一個若是 InstantCommand 動作，會在外層 cancelAll() 之前就執行：動作裡要先檢查 wasAborted()
public class DriveToPoseCommand extends CommandBase {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 底盤與控制器
    private final SwerveSubsystem swerve;
    private final DriveToPoseController controller;
    private final PinpointWatchdog watchdog = new PinpointWatchdog(AutoConstants.kPinpointFaultSamples);

    // 1-2 這段的目標
    private final Pose2d targetPose;          // 終點（m, rad）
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
     * @param swerve      底盤
     * @param targetPose  終點（位置 m、車頭角度 rad）
     * @param maxSpeedMps 這段的速度上限，單位 m/s
     * @param gains       調參值（多個 Command 可以共用同一份，調參工具改欄位就即時生效）
     */
    public DriveToPoseCommand(SwerveSubsystem swerve, Pose2d targetPose, double maxSpeedMps, AutoGains gains) {
        if (swerve == null || targetPose == null || gains == null) {
            throw new IllegalArgumentException("swerve / targetPose / gains 不可為 null");
        }
        this.swerve = swerve;
        this.controller = new DriveToPoseController(gains);
        this.targetPose = targetPose;
        this.maxSpeedMps = maxSpeedMps;
        addRequirements(swerve);
    }

    /** 用 Constants.AutoConstants 的預設調參值 */
    public DriveToPoseCommand(SwerveSubsystem swerve, Pose2d targetPose, double maxSpeedMps) {
        this(swerve, targetPose, maxSpeedMps, AutoGains.defaults());
    }

    // =====================================================================
    // 3. 生命週期
    // =====================================================================

    @Override
    public void initialize() {
        // 3-1 設目標；keep = false → 朝向控制器下一圈用量到的朝向重新 start（目標只展開一次）
        controller.setTarget(targetPose, maxSpeedMps, false);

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
        lastOutput = controller.calculate(swerve.getPose(), dtSec);
        swerve.drive(lastOutput.vxMps, lastOutput.vyMps, lastOutput.omegaRadPerSec, true, dtSec);
    }

    @Override
    public boolean isFinished() {
        return aborted || controller.atTarget();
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

    public DriveToPoseController getController() {
        return controller;
    }

    public PinpointWatchdog getWatchdog() {
        return watchdog;
    }

    /** 終點（m, rad） */
    public Pose2d getTargetPose() {
        return targetPose;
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

    /** 到終點的直線距離，單位 m */
    public double getDistanceErrorMeters() {
        return controller.getDistanceErrorMeters();
    }

    /** 朝向誤差（目標 − 連續朝向），單位 rad */
    public double getHeadingErrorRad() {
        return controller.getHeadingErrorRad();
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
