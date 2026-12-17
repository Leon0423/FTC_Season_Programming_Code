package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.command.CommandBase;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;

/**
 * 一段路徑的 Command：直線 = DriveToPoseController，曲線 = CurveFollower
 *
 *   純計算的控制器不變，這層只負責「硬體」：
 *     initialize() 設目標（朝向控制器下一圈用量到的朝向重新 start）、重設 dt 計時
 *     execute()    算速度 → swerve.drive(vx, vy, omega, true, dt)
 *     isFinished() 到點（停滿 settle、尾端逾時或段逾時）
 *     end()        stopModules()
 *   - dt 用 System.nanoTime() 量（Command 是硬體層；純計算類別只吃 dt，不讀時鐘）
 *   - Swerve_PoseAuto 和 tuning/AutoLiveTuner 共用（LinearOpMode 狀態機，自己呼叫生命週期）
 *
 * 用法（LinearOpMode 狀態機）：
 * <pre>
 *   swerve.periodic();                 // 每圈自己呼叫，而且只呼叫一次
 *   if (!cmd.isStarted()) cmd.initialize();
 *   cmd.execute();
 *   if (cmd.isFinished()) cmd.end(false);
 * </pre>
 *
 * 單位：位置 m、角度 rad、速度 m/s、時間 s。
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 生命週期（initialize / execute / isFinished / end）
 *   4. Telemetry 用 getter
 */
// ! 交給 CommandScheduler 跑時 swerve.periodic() 由 scheduler 呼叫，OpMode 迴圈不要再呼叫一次
public final class SegmentCommand extends CommandBase {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    public final PathSegment segment;
    private final SwerveSubsystem swerve;
    private final DriveToPoseController line;   // 曲線段為 null
    private final CurveFollower curve;          // 直線段為 null

    private boolean started = false;
    private long lastNanos = 0L;
    private FieldSpeeds lastOutput = FieldSpeeds.zero();

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /**
     * @param swerve  底盤
     * @param segment 這段路徑（PathBuilder 產生）
     * @param gains   調參值（多段共用同一份，調參工具改欄位就即時生效）
     */
    public SegmentCommand(SwerveSubsystem swerve, PathSegment segment, AutoGains gains) {
        this.swerve = swerve;
        this.segment = segment;
        this.line = segment.isCurve() ? null : new DriveToPoseController(gains);
        this.curve = segment.isCurve() ? new CurveFollower(gains) : null;
        addRequirements(swerve);
    }

    // =====================================================================
    // 3. 生命週期
    // =====================================================================

    @Override
    public void initialize() {
        // 3-1 設目標；朝向控制器下一圈用量到的朝向重新 start（目標只展開一次）
        if (curve != null) {
            curve.setPath(segment.curve, segment.targetPose.getHeading(), segment.maxSpeedMps);
        } else {
            line.setTarget(segment.targetPose, segment.maxSpeedMps, false);
        }
        // 3-2 dt 計時從現在開始
        lastOutput = FieldSpeeds.zero();
        lastNanos = System.nanoTime();
        started = true;
    }

    @Override
    public void execute() {
        // 3-3 這圈的 dt（clamp 到 [0, kMaxControlDtSec]，控制器與 drive() 的邊轉邊走補償用同一個值）
        long nowNanos = System.nanoTime();
        double dtSec = AutoMath.clampDtSec((nowNanos - lastNanos) / 1e9);
        lastNanos = nowNanos;

        // 3-4 算速度 → 場地座標輸出
        lastOutput = curve != null
                ? curve.calculate(swerve.getPose(), dtSec)
                : line.calculate(swerve.getPose(), dtSec);
        swerve.drive(lastOutput.vxMps, lastOutput.vyMps, lastOutput.omegaRadPerSec, true, dtSec);
    }

    @Override
    public boolean isFinished() {
        return curve != null ? curve.atTarget() : line.atTarget();
    }

    @Override
    public void end(boolean interrupted) {
        swerve.stopModules();
        lastOutput = FieldSpeeds.zero();
    }

    // =====================================================================
    // 4. Telemetry 用 getter
    // =====================================================================

    public boolean isStarted() {
        return started;
    }

    /** 曲線段的 CurveFollower（進度、偏離、交接）；直線段為 null */
    public CurveFollower getCurveFollower() {
        return curve;
    }

    /** 這段的 DriveToPose 控制器（曲線段 = 交接後停穩用的那個） */
    public DriveToPoseController getDriveToPose() {
        return curve != null ? curve.getDriveToPose() : line;
    }

    /** 最後一圈的輸出（場地座標）；結束後為 0 */
    public FieldSpeeds getLastOutput() {
        return lastOutput;
    }

    /** 直線：到終點的直線距離；曲線：交接前是沿曲線剩餘距離，交接後是直線距離。單位 m */
    public double getDistanceErrorMeters() {
        return (curve != null && !curve.isHandedOff())
                ? curve.getRemainingMeters()
                : getDriveToPose().getDistanceErrorMeters();
    }

    /** 目標 − 連續朝向，單位 rad（曲線交接前後都是同一個朝向控制器） */
    public double getHeadingErrorRad() {
        return getDriveToPose().getHeadingController().getErrorRad();
    }

    /** true = 這段是因為尾端逾時才換段（沒停穩）；停穩或段逾時時為 false */
    public boolean endedByTimeout() {
        DriveToPoseController controller = getDriveToPose();
        return !controller.isSettled() && controller.isEndTimedOut();
    }

    /**
     * true = 段逾時：從這段開始超過預估時間還沒到點（多半是被擋住），強制換段
     * ! 停穩 / 尾端逾時優先：同一圈兩者都成立時算正常到點
     */
    public boolean endedBySegmentTimeout() {
        DriveToPoseController controller = getDriveToPose();
        if (controller.isSettled() || controller.isEndTimedOut()) {
            return false;
        }
        return curve != null ? curve.isSegmentTimedOut() : controller.isSegmentTimedOut();
    }

    /** 這段已經跑了多久，單位 s（段逾時計時用） */
    public double getSegmentSec() {
        return curve != null ? curve.getSegmentSec() : line.getSegmentSec();
    }

    /** 這段的段逾時時間，單位 s（還沒開始時為無限大） */
    public double getSegmentTimeoutSec() {
        return curve != null ? curve.getSegmentTimeoutSec() : line.getSegmentTimeoutSec();
    }

    /** 到尾端後經過的時間，單位 s（曲線段交接前為 0） */
    public double getEndSec() {
        return getDriveToPose().getEndSec();
    }

    /** 偏離曲線的距離（有號，左邊為正），直線段回傳 0。單位 m */
    public double getCrossTrackErrorMeters() {
        return curve != null ? curve.getCrossTrackErrorMeters() : 0.0;
    }
}
