package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.PanelsView;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathBuilder;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower.AutoGains;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathSegment;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.SegmentCommand;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.AutoShotConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 自寫演算法 Swerve 自動：起點先射球，再照路線吸球、射球
 *
 * <pre>
 *   1. 欄位   2. 生命週期   3. 路徑   4. 每一段的動作   5. 狀態機   6. 射球   7. Telemetry   8. 內部類別
 * </pre>
 *
 * ! 這條路線只有藍方
 * ! INIT 時車子要靜止不動（約 1 s）：正在校正 Pinpoint 的 IMU
 * ! 位置全靠 Pinpoint（驅動馬達沒有編碼器），先用「Test_3_Pinpoint」確認方向
 */
@Autonomous(name = "Swerve_CustomAuto", group = "Swerve")
public class Swerve_CustomAuto extends OpObject {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 底盤、路徑
    private SwerveSubsystem swerve;
    private Pose2d startPose;                                  // 單位 m / rad
    private final List<SegmentCommand> commands = new ArrayList<>();
    private double[] pathXY;

    // 1-2 機構
    private AimTarget aim;
    private List<Turret> turrets;                              // 雙砲台車有兩座：A、B
    private List<Flywheel> flywheels;
    private Intake intake;

    // 1-3 射球
    private boolean shootNext;                                 // true = 停留時間到就射球
    private boolean lowerRakeOnFeed;                           // true = 這次開始送球時放下鏟花
    private boolean feeding;                                   // true = 已經開始送球
    private long shootNanos;                                   // 還沒送球：進入射球的時間；送球中：開始送球的時間
    private long intakeOffNanos;                               // 到這個時間改成 IDLE，0 = 沒有預約

    // 1-4 狀態機
    private AutoState state = AutoState.RUN;
    private boolean started;                                   // 按過 START 了嗎
    private int segmentIndex = 0;                              // 目前第幾段（從 0 開始）
    private long waitEndNanos;                                 // 等到這個時間才走下一段
    private boolean wheelsAimed;                               // 等待時輪子是否已經轉好
    private final List<String> results = new ArrayList<>();    // 每段的結果，跑完後整張顯示
    private String imuWarning = "";

    // =====================================================================
    // 2. OpObject 生命週期
    // =====================================================================

    @Override
    public void Init() {
        // 2-1 底盤
        swerve = new SwerveSubsystem(hardwareMap);

        // 2-2 機構：找不到硬體只會警告，不會當掉
        aim = new AimTarget(swerve, Alliance.BLUE);
        turrets = Turret.createAll(aim);
        flywheels = Flywheel.createAll(turrets);
        intake = new Intake();
        RegisterBehavior(aim);        // ! 要第一個掛，砲台和飛輪才會用到這一圈的瞄準結果
        turrets.forEach(this::RegisterBehavior);
        flywheels.forEach(this::RegisterBehavior);
        RegisterBehavior(intake);

        // 2-3 路徑
        AutoGains gains = AutoGains.defaults();
        PathBuilder builder = buildPath(gains);
        addActions(builder);
        startPose = builder.getStartPose();
        List<PathSegment> segments = builder.build();
        commands.addAll(SegmentCommand.createAll(swerve, segments, gains));
        pathXY = PathSegment.outline(segments);

        // 2-4 校正 IMU → 設定起點
        if (!swerve.recalibrateImu()) imuWarning = "! IMU 校正失敗：車子放穩不要動，重新按 INIT";
        swerve.resetOdometry(startPose);
        PanelsView.start();
    }

    @Override
    public void InitLoop() {
        swerve.periodic();
        updateInitTelemetry();
    }

    @Override
    public void Start() {
        // 2-5 再設一次起點，清掉 INIT 後的飄移
        started = true;
        swerve.resetOdometry(startPose);
        turrets.forEach(Turret::autoAim);
        setIntake(Intake.Mode.IDLE);
        intake.setRake(false);
        startShooting();         // 起點先射球
        resetMaxLoopMs();
    }

    @Override
    public void Loop() {
        swerve.periodic();   // 每圈呼叫一次，而且只呼叫一次
        updateFlywheel();
        updateState();
        swerve.savePoseForTeleOp();
        if (Debug.isLogCycle()) updateTelemetry();
    }

    @Override
    public void Stop() {
        PanelsView.stop();
        if (swerve == null) return;
        swerve.stopModules();
        if (!started) return;
        // 2-6 時間到時車子可能還在滑：等它停穩再存最後位置，TeleOp 才接得準
        // ! 最多等 0.4 s：SDK 等超過 0.9 s 會強制重開 App
        // ! 圈數上限不可拿掉：測試用的時鐘在 Stop() 裡不會走，只看時間會卡死
        long endNanos = SwerveModule.nanoClock.getAsLong() + 400_000_000L;
        for (int i = 0; i < 300 && SwerveModule.nanoClock.getAsLong() < endNanos
                && (swerve.getSpeedMps() > 0.03 || Math.abs(swerve.getVelOmegaRadPerSec()) > 0.05); i++) {
            swerve.periodic();
            swerve.savePoseForTeleOp();
        }
    }

    // =====================================================================
    // 3. 路徑設定（在這裡寫路徑）
    // =====================================================================

    // * 速度寫成 AutoConstants.kTopSpeedMps * 比例；kTopSpeedMps 已經乘過 85%（≈ 1.79 m/s），不用再乘
    // * 每段格式：終點 (x, y) 單位 in、終點車頭 heading 單位 deg、速度上限 speed 單位 m/s
    private static PathBuilder buildPath(AutoGains gains) {
        return new PathBuilder(135.83, 31.89, -90, gains)
                .line(135.04, 7.87).speed(AutoConstants.kTopSpeedMps * 1.00).passThrough()
                .curve(new double[][]{{48, 24}}, 24, 47.64).heading(-180).speed(AutoConstants.kTopSpeedMps * 1.00)
                .line(15.75, 47.64).speed(AutoConstants.kTopSpeedMps * 1.00)
                .curve(new double[][]{{66.5, 19.5}, {95, 37}}, 95.67, 15.75).heading(-90).speed(AutoConstants.kTopSpeedMps * 1.00)
                .line(126.38, 31.1).heading(-90).speed(AutoConstants.kTopSpeedMps * 1.00)
                .curve(new double[][]{{68, 36}}, 72.05, 7.87).speed(AutoConstants.kTopSpeedMps * 1.00).passThrough()
                .line(126.38, 31.1).speed(AutoConstants.kTopSpeedMps * 1.00)
                .line(41, 8.5).heading(90).speed(AutoConstants.kTopSpeedMps * 1.00);
    }

    // =====================================================================
    // 4. 每一段的動作（在這裡寫動作）
    // =====================================================================

    /**
     * segment(n) = buildPath() 的第 n 段。跟路線分開寫：從網頁貼上新的 buildPath() 時，動作不會不見
     * ! 路線增減段數時，這裡的編號也要改
     */
    private void addActions(PathBuilder path) {
        if (path.size() != 8) {
            throw new IllegalStateException("路線有 " + path.size() + " 段，但 addActions() 是照 8 段寫的，請一起改");
        }
        path.segment(1).atStart(() -> setIntake(Intake.Mode.INTAKE))
                .then(() -> intakeOffNanos = now() + toNanos(AutoShotConstants.kIntakeOffDelaySec));
        path.segment(2).then(() -> {
            setIntake(Intake.Mode.IDLE);
            shootNext = lowerRakeOnFeed = true;
        });
        path.segment(3).atStart(() -> setIntake(Intake.Mode.INTAKE))
                .then(action("吸球", AutoShotConstants.kCollectWaitSec, () -> shootNext = true));
        path.segment(4).then(action("吸球", AutoShotConstants.kCollectWaitSec, () -> setIntake(Intake.Mode.INTAKE)));
        path.segment(5).atStart(() -> setIntake(Intake.Mode.IDLE))
                .then(() -> shootNext = true);
        path.segment(6).atStart(() -> intake.setRake(false))
                .beforeEnd(AutoShotConstants.kIntakeLeadSec, () -> setIntake(Intake.Mode.INTAKE));
        path.segment(7).then(() -> shootNext = true);
    }

    /** 建立動作 */
    private static PathSegment.Action action(String name, double waitSec, Runnable body) {
        return new PathSegment.Action(name, waitSec, body);
    }

    /** 換進球模式，並取消還沒到的「稍後改成 IDLE」 */
    private void setIntake(Intake.Mode mode) {
        intakeOffNanos = 0L;
        intake.setMode(mode);
    }

    private static long now() {
        return SwerveModule.nanoClock.getAsLong();
    }

    private static long toNanos(double sec) {
        return (long) (sec * 1e9);
    }

    // =====================================================================
    // 5. 狀態機
    // =====================================================================

    private void updateState() {
        // 5-1 不知道車子在哪裡 → 立刻停車，不再繼續
        if (swerve.isPoseLost() && state != AutoState.DONE) state = AutoState.FAULT;
        if (intakeOffNanos != 0L && now() >= intakeOffNanos) setIntake(Intake.Mode.IDLE);

        switch (state) {
            case RUN:
                runSegment();
                break;
            case WAIT:
                waitForNext();
                break;
            case SHOOT:
                shoot();
                break;
            case FAULT:
                setIntake(Intake.Mode.OFF);
                swerve.stopModules();
                break;
            case DONE:
            default:
                setIntake(Intake.Mode.IDLE);
                swerve.stopModules();
                break;
        }
    }

    /** 跑目前這段 */
    private void runSegment() {
        SegmentCommand command = commands.get(segmentIndex);
        if (!command.isStarted()) command.initialize();
        command.execute();
        if (!command.isFinished()) return;

        command.end(false);
        results.add(command.segment.label + "：" + command.getResultText());
        double waitSec = command.runEndAction();
        segmentIndex++;
        wheelsAimed = false;
        waitEndNanos = now() + toNanos(waitSec);
        if (waitSec > 0.0) state = AutoState.WAIT;
        else nextStep();
    }

    /** 停留結束：要射球就先射，不然走下一段 */
    private void nextStep() {
        if (shootNext) startShooting();
        else state = segmentIndex >= commands.size() ? AutoState.DONE : AutoState.RUN;
    }

    /** 等待動作完成 */
    private void waitForNext() {
        holdStill();
        if (now() >= waitEndNanos) nextStep();
    }

    /** 停著，順便把輪子轉到下一段的出發方向 */
    private void holdStill() {
        PathSegment next = segmentIndex < commands.size() ? commands.get(segmentIndex).segment : null;
        if (!wheelsAimed && next != null && !next.isTurn()) {
            wheelsAimed = swerve.aimWheels(next.path.getStartTangentRad());
        } else {
            swerve.stopModules();
        }
    }

    // =====================================================================
    // 6. 射球（五次都走這裡）
    // =====================================================================

    /** 飛輪全程依距離轉，跑完或讀不到位置才停 */
    private void updateFlywheel() {
        aim.setParked(state == AutoState.SHOOT);   // 射球的震動也有車速，不能拿去補償
        for (Flywheel wheel : flywheels) {
            if (state == AutoState.DONE || state == AutoState.FAULT) wheel.stopWheel();
            else if (aim.hasDistance()) wheel.spinByDistance();
            else wheel.spinAt(FlywheelConstants.kNoTargetRpm);
        }
    }

    private void startShooting() {
        // * 沒有砲台的車不用停下來等，直接走下一段
        if (!SubsystemConstants.kHasShooter) {
            if (lowerRakeOnFeed) intake.setRake(true);
            shootNext = lowerRakeOnFeed = false;
            nextStep();
            return;
        }
        state = AutoState.SHOOT;
        shootNext = feeding = false;
        shootNanos = now();
    }

    /** 跟手動的 RT 一樣：第一顆前等飛輪與砲台到位，之後連續送；數滿或逾時就走 */
    private void shoot() {
        holdStill();
        double sec = (now() - shootNanos) / 1e9;
        if (!feeding) {
            // 6-1 還沒到位
            // * 雙砲台共用送球輪，要兩座都好
            boolean ready = flywheels.stream().allMatch(Flywheel::isAtSpeed)
                    && turrets.stream().allMatch(t -> t.isAtTarget(aim.getReadyToleranceDeg()));
            if (!ready && sec < AutoShotConstants.kReadyTimeoutSec) return;
            // 6-2 開始送球
            feeding = true;
            shootNanos = now();
            flywheels.forEach(Flywheel::resetShotCount);
            setIntake(Intake.Mode.SHOOT);
            if (lowerRakeOnFeed) intake.setRake(true);
            lowerRakeOnFeed = false;
            return;
        }
        // 6-3 射完
        boolean full = getShotCount() >= AutoShotConstants.kBallsPerShot;
        if (!full && sec < AutoShotConstants.kFeedTimeoutSec) return;
        results.add(String.format(Locale.US, "射球：數到 %d 顆，%.2f s%s", getShotCount(), sec, full ? "" : "（! 逾時）"));
        setIntake(Intake.Mode.IDLE);
        nextStep();
    }

    /** 每座加起來射了幾顆 */
    private int getShotCount() {
        return flywheels.stream().mapToInt(Flywheel::getShotCount).sum();
    }

    // =====================================================================
    // 7. Telemetry
    // =====================================================================

    /** INIT 畫面 */
    private void updateInitTelemetry() {
        telemetry.clear();
        if (!imuWarning.isEmpty()) telemetry.addLine(imuWarning);
        String unsavedPods = swerve.getUnsavedPods();
        // ! 斷線過又接回來也要重按 INIT：Pinpoint 可能重開機了，輪型、方向、IMU 校正都要重做
        telemetry.addLine(swerve.isPoseLost()
                ? "! 先不要按 START：讀不到 Pinpoint 或里程輪，檢查 I2C 線與里程輪線"
                : swerve.isPoseBroken() ? "! 先不要按 START：Pinpoint 斷線過，請重新按 INIT"
                : !unsavedPods.isEmpty() ? "! 先不要按 START：" + unsavedPods + " 還沒存零點，用調參網頁「輪子零點」存"
                : "準備完成，按 START 開始");
        telemetry.addLine("聯盟：藍（這條路線只有藍方）");
        if (!intake.hasRake()) telemetry.addLine("! 鏟花不會動：還沒量 kRakeUpPosition、kRakeDownPosition，或找不到伺服");
        telemetry.addData("起點", "%.1f, %.1f in   %.0f°", DistanceUnit.METER.toInches(startPose.getX()),
                DistanceUnit.METER.toInches(startPose.getY()), Math.toDegrees(startPose.getHeading()));
        for (int i = 0; i < commands.size(); i++) {
            telemetry.addLine(String.format(Locale.US, "  %d. %s", i + 1, commands.get(i).segment.label));
        }
        swerve.addTelemetry(telemetry);
        PanelsView.publish(swerve, 0.0, pathXY);
    }

    /** 主畫面，每秒 10 次 */
    private void updateTelemetry() {
        double targetMps = 0.0;
        if (state == AutoState.RUN) {
            addSegmentLine("行駛中");
            SegmentCommand command = commands.get(segmentIndex);
            if (command.isStarted()) {
                PathFollower follower = command.getFollower();
                targetMps = Math.abs(follower.getPlannedMps());
                telemetry.addData("還差", "%.1f cm   %.1f°", DistanceUnit.METER.toCm(follower.getDistanceToEndMeters()),
                        Math.abs(Math.toDegrees(follower.getHeadingErrorRad())));
                telemetry.addData("這段", "%.1f / %.1f s", follower.getElapsedSec(), follower.getTimeoutSec());
            }
        } else if (state == AutoState.WAIT) {
            addSegmentLine("等上一段的動作完成");
            telemetry.addData("上一段", results.get(results.size() - 1));
        } else if (state == AutoState.SHOOT) {
            telemetry.addLine(feeding ? "射球中：數到 " + getShotCount() + " 顆" : "等飛輪與砲台到位");
        } else {
            telemetry.addLine(state == AutoState.DONE ? "全部完成" : "! 已停車：讀不到 Pinpoint 或里程輪，自動中止");
            for (int i = 0; i < results.size(); i++) {
                telemetry.addLine(String.format(Locale.US, "  %d. %s", i + 1, results.get(i)));
            }
        }
        for (int i = 0; i < flywheels.size(); i++) {
            telemetry.addData(i == 0 ? "飛輪" : "飛輪 B", "%.0f / %.0f RPM", flywheels.get(i).getCurrentRpm(), flywheels.get(i).getTargetRpm());
        }
        telemetry.addData("進球", intake.getMode());
        swerve.addTelemetry(telemetry);
        PanelsView.publish(swerve, targetMps, pathXY);
    }

    private void addSegmentLine(String status) {
        telemetry.addLine(String.format(Locale.US, "第 %d / %d 段：%s｜%s",
                segmentIndex + 1, commands.size(), commands.get(segmentIndex).segment.label, status));
    }

    // =====================================================================
    // 8. 內部類別
    // =====================================================================

    private enum AutoState {
        RUN,     // 跑目前這段
        WAIT,    // 等動作完成
        SHOOT,   // 停著射球
        DONE,    // 全部完成
        FAULT    // 讀不到位置，已停車
    }
}
