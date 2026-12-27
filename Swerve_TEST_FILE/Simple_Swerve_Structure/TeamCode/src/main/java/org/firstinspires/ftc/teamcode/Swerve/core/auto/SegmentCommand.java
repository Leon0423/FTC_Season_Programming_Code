package org.firstinspires.ftc.teamcode.Swerve.core.auto;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower.AutoGains;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower.FieldSpeeds;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 執行一個 PathSegment：把 PathFollower（純計算）接到底盤，並負責計時與動作
 *
 * 用法（Swerve_PoseAuto、core/tuning/RouteTest）：
 * <pre>
 *   swerve.periodic();                           // 每圈只呼叫一次
 *   if (!command.isStarted()) command.initialize();
 *   command.execute();
 *   if (command.isFinished()) {
 *       command.end(false);
 *       double waitSec = command.runEndAction();  // 終點動作，回傳做完要等幾秒
 *   }
 * </pre>
 * ! 動作執行時不會更新感測器，動作裡不可以 sleep；要等待請用動作的 waitSec
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 生命週期
 *   4. 動作
 *   5. 讀取狀態
 */
public final class SegmentCommand {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 單位 rad：車頭差超過這麼多就不算到點，onlyWhenArrived() 的動作不做（鎖死，不調）
    private static final double kArrivedHeadingRad = Math.toRadians(10.0);

    public final PathSegment segment;
    private final SwerveSubsystem swerve;
    private final PathFollower follower;

    private boolean started = false;
    private long lastNanos;           // 單位 ns：上一圈的時間
    private int nextWaypoint = 0;     // 下一個還沒做的路點動作
    private double nextStartRad = Double.NaN;   // 單位 rad：下一段往哪個方向出發；NaN = 沒有下一段，或下一段是原地轉

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    private SegmentCommand(SwerveSubsystem swerve, PathSegment segment, AutoGains gains) {
        this.swerve = swerve;
        this.segment = segment;
        follower = new PathFollower(gains);
    }

    /** 整條路線一次建好；每一段都知道下一段往哪裡走，快停好時可以先轉輪子 */
    public static List<SegmentCommand> createAll(SwerveSubsystem swerve, List<PathSegment> segments, AutoGains gains) {
        List<SegmentCommand> commands = new ArrayList<>();
        for (PathSegment segment : segments) {
            if (!commands.isEmpty() && !segment.isTurn()) {
                commands.get(commands.size() - 1).nextStartRad = segment.path.getStartTangentRad();
            }
            commands.add(new SegmentCommand(swerve, segment, gains));
        }
        return commands;
    }

    // =====================================================================
    // 3. 生命週期
    // =====================================================================

    public void initialize() {
        follower.setSegment(segment);
        lastNanos = SwerveModule.nanoClock.getAsLong();
        nextWaypoint = 0;
        started = true;
    }

    /** 每圈：算速度 → 開車 → 經過路點就做動作 */
    public void execute() {
        long nowNanos = SwerveModule.nanoClock.getAsLong();
        double dtSec = SwerveMath.clampDtSec((nowNanos - lastNanos) / 1e9);
        lastNanos = nowNanos;

        FieldSpeeds speeds = follower.calculate(swerve.getPose(),
                swerve.getVelXMps(), swerve.getVelYMps(), swerve.getVelOmegaRadPerSec(),
                swerve.getLastDriveScale(), dtSec);
        // * 已經停在終點、只是在確認停穩：這段時間先把輪子轉到下一段的方向，每個轉角省約 0.1 s
        // * 驅動一樣是 0（煞車）；被推開時速度命令不是 0，會自動回去修正位置
        // ! 車頭要先在容許範圍內才可以：被撞歪時還要用 drive() 把車頭轉回來
        boolean still = speeds.vxMps == 0.0 && speeds.vyMps == 0.0 && speeds.omegaRadPerSec == 0.0
                && Math.abs(follower.getHeadingErrorRad()) < AutoConstants.kHeadingToleranceRad;
        if (still && !Double.isNaN(nextStartRad)) {
            swerve.aimWheels(nextStartRad);
        } else {
            swerve.drive(speeds.vxMps, speeds.vyMps, speeds.omegaRadPerSec, true, dtSec, follower.isAligning());
        }

        while (nextWaypoint < segment.waypoints.size()
                && follower.getProgressMeters() >= segment.waypoints.get(nextWaypoint).progressMeters) {
            run(segment.waypoints.get(nextWaypoint++).action);
        }
    }

    public boolean isFinished() {
        return follower.getResult() != PathFollower.Result.RUNNING;
    }

    /** 結束：停車（急轉彎的 passThrough 不停，直接接下一段） */
    public void end(boolean interrupted) {
        if (interrupted || segment.settle || !hasArrived()) swerve.stopModules();
    }

    // =====================================================================
    // 4. 動作
    // =====================================================================

    /**
     * 執行終點動作（先補做被擋住而沒經過的路點動作）
     *
     * @return 做完後要等幾秒
     */
    public double runEndAction() {
        while (nextWaypoint < segment.waypoints.size()) {
            run(segment.waypoints.get(nextWaypoint++).action);
        }
        return run(segment.endAction) ? segment.endAction.waitSec : 0.0;
    }

    /** @return true = 有執行；false = 沒有動作，或是「只在到點時執行」但沒到 */
    private boolean run(PathSegment.Action action) {
        if (action == null || (action.onlyWhenArrived && isFinished() && !hasArrived())) return false;
        if (action.body != null) action.body.run();
        return true;
    }

    /** true = 有到終點附近，車頭也大致對；段逾時（被擋住）或車頭差太多是 false */
    private boolean hasArrived() {
        return follower.getResult() != PathFollower.Result.SEGMENT_TIMEOUT
                && Math.abs(follower.getHeadingErrorRad()) < kArrivedHeadingRad;
    }

    // =====================================================================
    // 5. 讀取狀態
    // =====================================================================

    public boolean isStarted() {
        return started;
    }

    /** 結果與最終誤差，例如「到點 1.50 s，差 0.3 cm 0.5°」 */
    public String getResultText() {
        return String.format(Locale.US, "%s %.2f s，差 %.1f cm %.1f°", describe(follower.getResult()),
                follower.getElapsedSec(), DistanceUnit.METER.toCm(follower.getDistanceToEndMeters()),
                Math.abs(Math.toDegrees(follower.getHeadingErrorRad())));
    }

    private static String describe(PathFollower.Result result) {
        switch (result) {
            case ARRIVED:
                return "到點";
            case PASSED:
                return "通過";
            case END_TIMEOUT:
                return "! 尾端逾時（推不動，差一點點）";
            case SEGMENT_TIMEOUT:
                return "! 段逾時（被擋住，沒到點）";
            case RUNNING:
            default:
                return "行駛中";
        }
    }

    /** 進度、誤差、結果都從這裡讀 */
    public PathFollower getFollower() {
        return follower;
    }
}
