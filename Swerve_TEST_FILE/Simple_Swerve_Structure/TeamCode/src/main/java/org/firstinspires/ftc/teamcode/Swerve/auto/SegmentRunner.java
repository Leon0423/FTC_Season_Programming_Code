package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.command.Command;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;

/**
 * 一段路徑 + 對應的 Command（直線 = DriveToPoseCommand，曲線 = FollowCurveCommand）
 *
 *   用法 B（LinearOpMode 狀態機）的包裝：統一兩種 Command 的
 *   initialize / execute / isFinished / end 與 telemetry getter。
 *   Swerve_PoseAuto 和 tuning/AutoLiveTuner 共用這個類別。
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 生命週期（initialize / execute / isFinished / end）
 *   4. 讀取狀態
 */
public final class SegmentRunner {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    public final PathSegment segment;
    public final DriveToPoseCommand lineCommand;    // 曲線段為 null
    public final FollowCurveCommand curveCommand;   // 直線段為 null
    private boolean started = false;
    private boolean running = false;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public SegmentRunner(PathSegment segment, SwerveSubsystem swerve, AutoGains gains) {
        this.segment = segment;
        if (segment.isCurve()) {
            this.lineCommand = null;
            this.curveCommand = new FollowCurveCommand(swerve, segment.curve,
                    segment.targetPose.getHeading(), segment.maxSpeedMps, gains);
        } else {
            this.lineCommand = new DriveToPoseCommand(swerve, segment.targetPose, segment.maxSpeedMps, gains);
            this.curveCommand = null;
        }
    }

    // =====================================================================
    // 3. 生命週期
    // =====================================================================

    public Command command() {
        return curveCommand != null ? curveCommand : lineCommand;
    }

    public boolean isStarted() {
        return started;
    }

    public void initialize() {
        started = true;
        running = true;
        command().initialize();
    }

    public void execute() {
        command().execute();
    }

    public boolean isFinished() {
        return command().isFinished();
    }

    /** 只在跑過 initialize() 且還沒 end() 時才呼叫 Command 的 end()（finally 重複呼叫也安全） */
    public void end(boolean interrupted) {
        if (!running) {
            return;
        }
        running = false;
        command().end(interrupted);
    }

    // =====================================================================
    // 4. 讀取狀態
    // =====================================================================

    public boolean isCurve() {
        return curveCommand != null;
    }

    public boolean wasAborted() {
        return curveCommand != null ? curveCommand.wasAborted() : lineCommand.wasAborted();
    }

    public String getAbortReason() {
        return curveCommand != null ? curveCommand.getAbortReason() : lineCommand.getAbortReason();
    }

    public FieldSpeeds getLastOutput() {
        return curveCommand != null ? curveCommand.getLastOutput() : lineCommand.getLastOutput();
    }

    /** 直線：到終點的直線距離；曲線：交接前是沿曲線剩餘距離，交接後是直線距離。單位 m */
    public double getDistanceErrorMeters() {
        return curveCommand != null ? curveCommand.getDistanceErrorMeters() : lineCommand.getDistanceErrorMeters();
    }

    /** 目標 − 連續朝向，單位 rad */
    public double getHeadingErrorRad() {
        return curveCommand != null ? curveCommand.getHeadingErrorRad() : lineCommand.getHeadingErrorRad();
    }

    /** 這段的 DriveToPose 控制器（曲線段 = 交接後停穩用的那個） */
    public DriveToPoseController getDriveToPose() {
        return curveCommand != null ? curveCommand.getFollower().getDriveToPose() : lineCommand.getController();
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
        return curveCommand != null
                ? curveCommand.getFollower().isSegmentTimedOut()
                : controller.isSegmentTimedOut();
    }

    /** 這段已經跑了多久，單位 s（段逾時計時用） */
    public double getSegmentSec() {
        return curveCommand != null ? curveCommand.getFollower().getSegmentSec() : lineCommand.getController().getSegmentSec();
    }

    /** 這段的段逾時時間，單位 s（還沒開始時為無限大） */
    public double getSegmentTimeoutSec() {
        return curveCommand != null
                ? curveCommand.getFollower().getSegmentTimeoutSec()
                : lineCommand.getController().getSegmentTimeoutSec();
    }

    /** 到尾端後經過的時間，單位 s（曲線段交接前為 0） */
    public double getEndSec() {
        return getDriveToPose().getEndSec();
    }

    /** 偏離曲線的距離（有號，左邊為正），直線段回傳 0。單位 m */
    public double getCrossTrackErrorMeters() {
        return curveCommand != null ? curveCommand.getCrossTrackErrorMeters() : 0.0;
    }
}
