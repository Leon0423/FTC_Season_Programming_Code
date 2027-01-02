package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

import java.util.ArrayList;
import java.util.List;

/**
 * Swerve 自動
 * ! 不要在這裡建 SwerveSubsystem（會搶 Pinpoint）
 * ! 按 INIT 時車子要靜止：Pinpoint 正在校正 IMU
 */
@Autonomous(name = "Swerve_PedroAuto", group = "Swerve")
public class Swerve_PedroAuto extends OpObject {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    /** 還沒按 START / 走路徑中 / 到點後停留 / 射球：對準、飛輪加速、送球 / 全部跑完 / 讀不到位置而結束 */
    private enum State { WAITING, DRIVING, PAUSING, AIMING, SPINNING, FEEDING, DONE, LOST }

    // 1-0 時間參數（單位 s）
    private static final double kCollectWaitSec = 1.5;       // 到點後等球吸進來
    private static final double kStartAimSettleSec = 0.5;    // ! 位置型伺服沒有編碼器，命令一送出就算對準，要多等它轉到
    private static final double kAimSettleSec = 0.2;
    private static final double kAimTimeoutSec = 1.0;
    private static final double kSpinTimeoutSec = 2.0;       // 轉速一直到不了也照射
    // TODO: 實車量射完 4 顆要多久（沒有球的感測器，只能用時間算）
    private static final double kFeedSec = 2.0;

    // 1-1 硬體
    private Follower follower;
    private PedroConstants.SafePinpoint pinpoint;
    private PedroConstants.CompensatedSwerve drivetrain;       // 電池電壓從這裡拿，不另外讀

    // 1-2 機構
    private AimTarget aim;
    private List<Turret> turrets;                              // 雙砲台車有兩座：A、B
    private List<Flywheel> flywheels;
    private Intake intake;
    private Alliance alliance = Alliance.BLUE;

    // 1-3 步驟與狀態
    private Pose startPose = Pose.zero();
    private final List<Step> steps = new ArrayList<>();
    private int stepIndex = 0;                                 // 目前第幾段（從 0 開始）
    private State state = State.WAITING;
    private long stateStartNanos;                              // 什麼時候進入目前狀態
    private int timeoutCount = 0;                              // 有幾段是逾時結束的

    // =====================================================================
    // 2. 路線（學生改這裡）
    // =====================================================================

    /**
     * 2-1 所有路徑都寫在這裡
     * ! 曲線會自動照彎度減速，但還是會往內切約 1 ~ 1.5 in（模擬值），不要貼著障礙物畫
     * ! 不能只原地轉（起點和終點同一點，INIT 會出錯）：要邊走邊轉，而且至少走 6 in
     * ! 走不到 6 in 又要轉很多時，到點那一刻車頭還沒轉完，動作不要放在這一段
     */
    // ! 要跟 Swerve_CustomAuto 的 buildPath() 是同一條路線，改這裡時那邊也要改
    // * 限速 1 = AutoConstants.kTopSpeedMps（≈ 1.79 m/s，跟自寫的上限一樣）、0.82 ≈ 1.47 m/s（自寫沒寫速度時的預設）
    private void buildSteps() {
        startPose = new Pose(136, 55, Math.toRadians(-90));

        addStep("第 1 段", line(new Pose(136, 55), new Pose(134, 10))
                .linear(Math.toRadians(270), Math.toRadians(-90))
                .with(PedroConstants.foresightConfig.maxPathSpeed.at(0.82)), kCollectWaitSec, () -> { })
                .whileDriving(0.0, this::startIntake);
        addStep("第 2 段", line(new Pose(134, 10), new Pose(35.5, 40))
                .linear(Math.toRadians(270), Math.toRadians(175))
                .with(PedroConstants.foresightConfig.maxPathSpeed.at(1.0)), 0, () -> { })
                .thenShoot();
        addStep("第 3 段", line(new Pose(35.5, 40), new Pose(15.75, 48))
                .linear(Math.toRadians(175), Math.toRadians(180))
                .with(PedroConstants.foresightConfig.maxPathSpeed.at(1.0)), kCollectWaitSec, () -> { })
                .whileDriving(0.0, this::lowerRake)
                .whileDriving(0.0, this::startIntake)
                .thenShoot();
        addStep("第 4 段", line(new Pose(15.75, 48), new Pose(96, 24))
                .linear(Math.toRadians(180), Math.toRadians(-35))
                .with(PedroConstants.foresightConfig.maxPathSpeed.at(1.0)), 0, () -> { });
        addStep("第 5 段", line(new Pose(96, 24), new Pose(96, 14.96))
                .linear(Math.toRadians(-35), Math.toRadians(-90))
                .with(PedroConstants.foresightConfig.maxPathSpeed.at(1.0)), kCollectWaitSec, () -> { })
                .whileDriving(0.0, this::startIntake)
                .thenShoot();
        addStep("第 6 段", curve(new Pose(96, 14.96), new Pose(76.5, 20.5), new Pose(40, 9))
                .linear(Math.toRadians(270), Math.toRadians(90))
                .with(PedroConstants.foresightConfig.maxPathSpeed.at(1.0)), 0, () -> { })
                .whileDriving(0.5, this::raiseRake);
    }

    // 2-2 動作：每個 function 只會被呼叫一次
    // ! 裡面只能「下命令」就結束，不可以寫 sleep() 或 while 等待：整個迴圈會卡住，底盤也跟著失控

    private void startIntake() {
        intake.setMode(Intake.Mode.INTAKE);
    }

    // TODO: 量好 IntakeConstants 的鏟花位置後，在這裡呼叫 intake.setRake(true)
    private void lowerRake() { }

    // TODO: 量好 IntakeConstants 的鏟花位置後，在這裡呼叫 intake.setRake(false)
    private void raiseRake() { }

    /**
     * 加一段
     * ! 被擋住、逾時也會做。放置、夾取這種到點才能做的，後面加 .onlyWhenArrived()
     */
    private Step addStep(String name, Path path, double pauseSec, Runnable onArrive) {
        Step step = new Step(name, path, pauseSec, onArrive);
        steps.add(step);
        return step;
    }

    // =====================================================================
    // 3. OpObject 生命週期
    // =====================================================================

    @Override
    public void Init() {
        buildSteps();
        follower = PedroConstants.create(hardwareMap);
        pinpoint = (PedroConstants.SafePinpoint) follower.localizer;
        drivetrain = (PedroConstants.CompensatedSwerve) follower.drivetrain;
        follower.setPose(startPose);

        aim = new AimTarget(follower, alliance);
        turrets = Turret.createAll(aim);
        flywheels = Flywheel.createAll(turrets);
        intake = new Intake();
        RegisterBehavior(aim);        // ! 要第一個掛，砲台和飛輪才會用到這一圈的瞄準結果
        turrets.forEach(this::RegisterBehavior);
        flywheels.forEach(this::RegisterBehavior);
        RegisterBehavior(intake);
    }

    @Override
    public void InitLoop() {
        // ! Start + B 是 Driver Station 指定手把的組合鍵，不能當成選紅方
        if (gamepad1.x) alliance = Alliance.BLUE;
        if (gamepad1.b && !gamepad1.start) alliance = Alliance.RED;
        aim.setAlliance(alliance);
        follower.update();
        telemetry.clear();
        String unsavedPods = drivetrain.getUnsavedPods();
        telemetry.addLine(pinpoint.isLost() ? "! 讀不到 Pinpoint：檢查 I2C 線與里程輪線，接好後重新按 INIT"
                : !unsavedPods.isEmpty() ? "! 先不要按 START：" + unsavedPods + " 還沒存零點，用調參網頁「輪子零點」存"
                : "可以開始");
        telemetry.addData("聯盟", alliance == Alliance.BLUE ? "藍（按 B 改紅）" : "紅（按 X 改藍）");
        telemetry.addData("Pinpoint", pinpoint.statusText());
        telemetry.addData("路線", "共 %d 段", steps.size());
        addPoseTelemetry();
    }

    @Override
    public void Start() {
        follower.setPose(startPose);
        stepIndex = -1;          // -1 = 還在起點：先射球
        turrets.forEach(Turret::autoAim);
        setState(State.AIMING);
    }

    @Override
    public void Loop() {
        follower.update();
        updateSteps();
        if (state != State.LOST) savePoseForTeleOp();
        if (Debug.isLogCycle()) addTelemetry();
    }

    @Override
    public void Stop() {
        if (follower == null) return;
        stopDriving();
        if (state == State.WAITING || state == State.LOST) return;   // 沒開始過或位置不能相信，不存
        // ! 最多等 0.5 s：SDK 等超過 0.9 s 會強制重開 App。圈數上限不可拿掉：測試用的時鐘不會走，只看時間會卡死
        ElapsedTime sliding = new ElapsedTime();
        for (int i = 0; i < 500 && sliding.seconds() < 0.5; i++) {
            follower.update();
            if (!pinpoint.isLost()) savePoseForTeleOp();
        }
    }

    // =====================================================================
    // 4. 步驟流程
    // =====================================================================

    /** 每圈檢查一次：要不要換到下一個狀態 */
    private void updateSteps() {
        if (state != State.LOST && pinpoint.isLost()) giveUp();
        // ! 前三個不能寫成 else if：到點、停留 0 秒、開始對準要在同一圈做完，車子才不會多停一下
        if (state == State.DRIVING) updateDriving();
        if (state == State.PAUSING) updatePausing();
        if (state == State.AIMING) updateAiming();
        else if (state == State.SPINNING) updateSpinning();
        else if (state == State.FEEDING) updateFeeding();
    }

    /**
     * 4-1 位置不能相信就停車
     * ! 不會自己恢復：Pinpoint 斷電重開後位置會從 (0, 0, 0) 重新算，繼續走會走錯地方
     */
    private void giveUp() {
        stopDriving();
        flywheels.forEach(Flywheel::stopWheel);
        intake.setMode(Intake.Mode.OFF);
        setState(State.LOST);
    }

    /** 4-2 走路徑中：做邊走邊做的動作；到點或逾時就換停留 */
    private void updateDriving() {
        Step step = steps.get(stepIndex);
        boolean arrived = !follower.isBusy();
        step.runDrivingActions(follower.completion());
        if (!arrived && stateSec() <= step.timeoutSec) return;

        if (!arrived) {
            timeoutCount++;
            stopDriving();   // 被擋住時不要一直推
        }
        step.runDrivingActions(1.0);
        if (arrived || !step.onlyWhenArrived) step.onArrive.run();
        setState(State.PAUSING);
    }

    /** 4-3 停留時間到：要射球就先射，不然直接下一段 */
    private void updatePausing() {
        Step step = steps.get(stepIndex);
        if (stateSec() < step.pauseSec) return;
        if (step.shoot) {
            setState(State.AIMING);
        } else {
            intake.setMode(Intake.Mode.IDLE);
            startStep(stepIndex + 1);
        }
    }

    /** 4-4 射球一：等砲台對準，再讓飛輪加速 */
    private void updateAiming() {
        intake.setMode(Intake.Mode.IDLE);
        // * 沒有砲台的車不用停下來等，直接走下一段
        if (!SubsystemConstants.kHasShooter) {
            startStep(stepIndex + 1);
            return;
        }
        double settleSec = stepIndex < 0 ? kStartAimSettleSec : kAimSettleSec;
        boolean aimed = stateSec() >= settleSec
                && turrets.stream().allMatch(t -> t.isAtTarget(aim.getReadyToleranceDeg()));
        if (!aimed && stateSec() < kAimTimeoutSec) return;
        for (Flywheel wheel : flywheels) {
            if (aim.hasDistance()) wheel.spinByDistance();
            else wheel.spinAt(FlywheelConstants.kNoTargetRpm);
        }
        setState(State.SPINNING);
    }

    /** 4-5 射球二：轉速到了就送球 */
    private void updateSpinning() {
        if (!flywheels.stream().allMatch(Flywheel::isAtSpeed) && stateSec() < kSpinTimeoutSec) return;
        intake.setMode(Intake.Mode.SHOOT);
        setState(State.FEEDING);
    }

    /** 4-6 射球三：送完就走下一段 */
    private void updateFeeding() {
        if (stateSec() < kFeedSec) return;
        intake.setMode(Intake.Mode.IDLE);
        flywheels.forEach(Flywheel::stopWheel);
        startStep(stepIndex + 1);
    }

    /** 開始第 index 段 */
    private void startStep(int index) {
        if (index >= steps.size()) {
            setState(State.DONE);
            return;
        }
        stepIndex = index;
        follower.follow(steps.get(index).path);
        setState(State.DRIVING);
    }

    private void setState(State newState) {
        state = newState;
        stateStartNanos = SwerveModule.nanoClock.getAsLong();
    }

    /** 進入目前狀態多久 (s) */
    private double stateSec() {
        return (SwerveModule.nanoClock.getAsLong() - stateStartNanos) / 1e9;
    }

    /** 立刻停車 */
    private void stopDriving() {
        // ! follower.stop() 只是放掉路徑，馬達要等下一次 update() 才會停，所以要再叫底盤停一次
        follower.stop();
        follower.drivetrain.stop();
    }

    // =====================================================================
    // 5. Auto → TeleOp 位置交接
    // =====================================================================

    /**
     * 每圈存位置給 TeleOp
     * ! Pedro 是 in / rad，savePose() 要 m / rad，x、y 要先換成公尺
     */
    private void savePoseForTeleOp() {
        Pose pose = follower.pose();
        SwerveSubsystem.savePose(new Pose2d(
                DistanceUnit.INCH.toMeters(pose.x()),
                DistanceUnit.INCH.toMeters(pose.y()),
                pose.heading()));
    }

    // =====================================================================
    // 6. Telemetry
    // =====================================================================

    /** 自動中的畫面 */
    private void addTelemetry() {
        telemetry.addData("狀態", stateText());
        if (state == State.DRIVING) {
            telemetry.addData("還差", "%.1f in｜%.1f / %.1f s", follower.pose().distance(
                    steps.get(stepIndex).path.endPose()), stateSec(), steps.get(stepIndex).timeoutSec);
        }
        addPoseTelemetry();
        telemetry.addData("逾時段數", timeoutCount);
    }

    /** 位置與電池 */
    private void addPoseTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("位置", "x %.1f in, y %.1f in, %.1f°",
                pose.x(), pose.y(), Math.toDegrees(Angle.normalizeSigned(pose.heading())));
        double volts = drivetrain.getBatteryVolts();
        telemetry.addData("電池", "%.1f V%s", volts, volts < DriveConstants.kLowBatteryVolts ? "（! 偏低，請更換）" : "");
    }

    /** 例如「第 2 / 3 段：去拿取點｜行駛中」 */
    private String stateText() {
        if (state == State.LOST) return "! 讀不到 Pinpoint，已停車：檢查 I2C 線與里程輪線";
        if (state == State.DONE) return "全部跑完";
        String doing = state == State.DRIVING ? "行駛中" : state == State.PAUSING ? "停留中"
                : state == State.AIMING ? "砲台對準中" : state == State.SPINNING ? "飛輪加速中" : "射球中";
        if (stepIndex < 0) return "起點｜" + doing;
        return String.format("第 %d / %d 段：%s｜%s", stepIndex + 1, steps.size(), steps.get(stepIndex).name, doing);
    }

    // =====================================================================
    // 7. 內部類別
    // =====================================================================

    /** 一段路徑 + 途中與到點後要做的事 */
    private static final class Step {
        final String name;
        final Path path;
        final double pauseSec;
        final Runnable onArrive;
        final double timeoutSec;    // 走超過這麼久就放棄
        boolean onlyWhenArrived;    // true = 逾時就不做動作
        boolean shoot;              // true = 停留完射球
        private final List<Double> drivingAt = new ArrayList<>();         // 走到幾成（0 ~ 1）時做
        private final List<Runnable> drivingActions = new ArrayList<>();

        Step(String name, Path path, double pauseSec, Runnable onArrive) {
            this.name = name;
            this.path = path;
            this.pauseSec = pauseSec;
            this.onArrive = onArrive;
            this.timeoutSec = 2.0 + path.curve.length() / 10.0;
        }

        /** 真的到點才做動作 */
        Step onlyWhenArrived() {
            onlyWhenArrived = true;
            return this;
        }

        /** 停留完射球 */
        Step thenShoot() {
            shoot = true;
            return this;
        }

        /**
         * 邊走邊做：這段走到 progress時做一次，車子不會停
         * ! 被擋住、逾時也會在這段結束時補做
         */
        Step whileDriving(double progress, Runnable action) {
            drivingAt.add(progress);
            drivingActions.add(action);
            return this;
        }

        /** 做掉所有已經走到的動作 */
        void runDrivingActions(double progress) {
            for (int i = 0; i < drivingAt.size(); ) {
                if (progress < drivingAt.get(i)) {
                    i++;
                } else {
                    drivingAt.remove(i);
                    drivingActions.remove(i).run();
                }
            }
        }
    }
}
