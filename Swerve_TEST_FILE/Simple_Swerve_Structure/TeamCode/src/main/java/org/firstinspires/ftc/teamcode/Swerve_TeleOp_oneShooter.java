package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.robot.config.RobotConfig;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.PanelsView;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.core.teleop.JoystickDrive;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.arch.utils.LiveTune;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.ShotLog;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.AimConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * 手動（單砲台）：底盤 + 進球 + 飛輪 + 砲台
 *
 * <pre>
 *   只用手把 1（手把 2 沒有功能）
 *   左 / 右搖桿     平移 / 旋轉
 *   LT              吸球（最優先）
 *   RT              射球：飛輪、砲台準備好才送球，最多等 kShootMaxWaitSec；雙砲台要兩座都好
 *   LB              吐球
 *   十字鍵 ↑ / ↓    飛輪轉速 +100 / -100（改成固定轉速）；實測中改的是試射轉速
 *   十字鍵 → / ←    飛輪轉速 +50 / -50
 *   BACK            飛輪改回依距離
 *   RB + 十字鍵     ← / → 平移速度，↑ / ↓ 旋轉速度
 *   A               目前車頭 = 駕駛的前方
 *   B               車頭鎖定 開 / 關（INIT 時：選紅方）
 *   X               路線修正 開 / 關，只有開了 pathCorrection 的程式才有（INIT 時：選藍方）
 *   Y               場地視角 / 車頭視角
 *   其他（實測、砲台修正、翹頭）在電腦網頁的即時調整
 * </pre>
 */
// ! @Disabled 不可刪：由 <車名>_Constants 的 opModes 決定哪台車看得到
@TeleOp(name = "Swerve_TeleOp_單炮", group = "Swerve")
@Disabled
public class Swerve_TeleOp_oneShooter extends OpObject {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 小參數（鎖死，不調）
    private static final double kTriggerPressed = 0.5;     // 板機按超過一半才算
    private static final double kSwingDeg = 30.0;          // 砲台差超過這麼多 = 正在繞圈，RT 按著也先不送球
    private static final double kShootMaxWaitSec = 0.7;    // RT 按住這麼久還沒準備好就直接射
    private static final double kStillMps = 0.05;          // 比這慢算停著
    private static final double kParkedMps = 0.15;         // 沒推搖桿又比這慢：瞄準時當作停著（射球震動也有車速）
    private static final double kParkedRadPerSec = 0.3;
    private static final double kLaunchMps = 1.8;          // 量「從停著加速到這個速度」花多久
    private static final double kBigRpmStep = 100.0;       // 十字鍵 ↑ / ↓ 按一下
    private static final double kSmallRpmStep = 50.0;      // 十字鍵 ← / → 按一下
    private static final double kTrimStepDeg = 0.25;       // 砲台修正的滑桿一格
    private static final double kMaxTrimDeg = 15.0;

    // 1-2 底盤
    private SwerveSubsystem swerve;
    private final JoystickDrive drive = new JoystickDrive();
    private boolean fieldRelative = true;      // true = 場地視角
    private double driverForwardRad = 0.0;     // 搖桿往前對應的場地方向
    protected boolean pathCorrection = false;  // true = 這個 OpMode 有路線修正
    private boolean pathCorrectionOn = true;

    // 1-3 機構：turret、flywheel = 第一座（A）；清單 = 全部，雙砲台有兩座
    protected boolean twoShooters = false;      // true = 雙砲台
    private List<Turret> turrets;
    private List<Flywheel> flywheels;
    private AimTarget aim;
    private Turret turret;
    private Flywheel flywheel;
    private Intake intake;

    private static Alliance alliance = Alliance.BLUE;

    // 1-4 射球
    private boolean feeding = false;                              // true = 這次按 RT 已經開始送球
    private final ElapsedTime shootTimer = new ElapsedTime();     // RT 按住多久

    // 1-5 速度紀錄（只給畫面看）
    private double maxSpeedMps = 0.0;
    private double lastLaunchSec = 0.0;
    private double bestLaunchSec = 0.0;                           // 歸零之後最快的一次
    private boolean launching = false;                            // true = 這次是從停著起步
    private final ElapsedTime launchTimer = new ElapsedTime();    // 開始推搖桿之後多久

    // 1-6 即時調整
    private static final int kTurretStop = 0, kTurretAim = 1, kTurretMeasure = 2;   // 量伺服：2 = A、3 = B
    private double startPushPower = OIConstants.kTeleMaxPushPower;
    private int turretMode = kTurretAim;                          // 停住、自動瞄準、量伺服（SERVO 型才有）
    private int flywheelMode = 0;                                 // 0 = 依距離，1 = 固定轉速，2 = 關
    private double fixedRpm = FlywheelConstants.kNoTargetRpm;
    private final double[] turretGains = {TurretConstants.kP, TurretConstants.kD, TurretConstants.kF, TurretConstants.kV,
            TurretConstants.kDeadbandDeg, TurretConstants.kMaxPower};
    // CR 型砲台：{A 的零點, B 的零點, 最小, 最大}，單位 deg
    private final double[] turretOffsetDeg = {TurretConstants.kEncoderOffsetDeg, TurretConstants.kSecondEncoderOffsetDeg};
    private double servoCenter = TurretConstants.kCenterPosition, servoLeadSec = TurretConstants.kServoLeadSec;   // SERVO 型砲台
    private double secondCenter = TurretConstants.kSecondCenterPosition;
    private boolean twoPoints = AimConstants.kPairTwoPoints;
    private double pairGapInches = AimConstants.kPairGapInches;
    private double servoMin = TurretConstants.kMinPosition, servoMax = TurretConstants.kMaxPosition;
    private double secondTrimDeg = TurretConstants.kSecondAngleTrimDeg;   // B 的目標角度修正，A、單砲台用 turretTrimDeg
    private double turretTrimDeg = TurretConstants.kAngleTrimDeg, servoRangeDeg = TurretConstants.kServoRangeDeg;
    private double servoPosition = TurretConstants.kCenterPosition;   // 量伺服時要轉到哪裡
    private final double[] flywheelGains = {FlywheelConstants.kP, FlywheelConstants.kF};

    // 1-7 實測：一座飛輪一份；shots = 現在選的那一份
    private final List<ShotLog> shotLogs = new ArrayList<>();
    private ShotLog shots;
    private int shotSide = 0;                                     // 0 = A（單砲台），1 = B

    // =====================================================================
    // 2. INIT 與 START
    // =====================================================================

    @Override
    public void Init() {
        // ! 單炮程式配單砲台車、雙炮程式配雙砲台車：混用會去轉沒裝的那一座，或少轉一座
        if (twoShooters != (TurretConstants.kCount == 2)) {
            throw new IllegalStateException("這支是" + (twoShooters ? "雙" : "單") + "砲台的程式，這台車 "
                    + RobotConfig.current.name + " 有 " + TurretConstants.kCount + " 座砲台：檢查 turret.kCount 與 opModes");
        }
        // 2-1 底盤
        swerve = new SwerveSubsystem(hardwareMap);
        swerve.setVoltageCompensation(DriveConstants.kTeleOpVoltageCompensation);
        swerve.setStartPushPower(startPushPower);

        // 2-2 機構：掛上之後每圈自動執行，找不到硬體只會警告、不會當掉
        aim = new AimTarget(swerve, alliance);
        turrets = Turret.createAll(aim, twoShooters);
        flywheels = Flywheel.createAll(turrets);
        turret = turrets.get(0);
        flywheel = flywheels.get(0);
        if (twoShooters) turretTrimDeg = TurretConstants.kPairAAngleTrimDeg;
        intake = new Intake();
        RegisterBehavior(aim);        // ! 要第一個掛，砲台和飛輪才會用到這一圈的瞄準結果
        turrets.forEach(this::RegisterBehavior);
        flywheels.forEach(this::RegisterBehavior);
        RegisterBehavior(intake);

        shotLogs.clear();
        for (int i = 0; i < turrets.size(); i++) shotLogs.add(new ShotLog(swerve, aim, turrets.get(i), flywheels.get(i)));
        shotSide = 0;
        shots = shotLogs.get(0);
        registerLiveTune();
        shots.show("");
        PanelsView.start();
    }

    @Override
    public void InitLoop() {
        LiveTune.apply();

        // 2-3 X = 藍方、B = 紅方
        // ! Start + B 是 Driver Station 指定手把的組合鍵，不能當成選紅方
        if (gamepad1.x) alliance = Alliance.BLUE;
        if (gamepad1.b && !gamepad1.start) alliance = Alliance.RED;
        aim.setAlliance(alliance);   // 決定瞄準哪一側的籃框

        // 2-4 按 START 前就看得到問題：Pinpoint 沒接、輪子沒存零點、電池偏低
        swerve.periodic();
        if (LiveTune.isWatched()) LiveTune.publish(liveView());
        telemetry.clear();
        String unsavedPods = swerve.getUnsavedPods();
        if (!unsavedPods.isEmpty()) {
            telemetry.addLine("! 先不要開：" + unsavedPods + " 還沒存零點，用調參網頁「輪子零點」存");
        } else if (swerve.isHeadingBroken() && !swerve.isPoseLost()) {
            telemetry.addLine("! Pinpoint 剛剛斷線過：車頭擺正，重新按 INIT");
        } else if (!swerve.isPoseLost()) {
            telemetry.addLine("準備完成，按 START 開車");
        }
        telemetry.addData("車", RobotConfig.current.name);
        telemetry.addData("聯盟", alliance == Alliance.BLUE ? "藍（按 B 改紅）" : "紅（按 X 改藍）");
        telemetry.addData("起始位置", swerve.wasStartPoseFromAuto()
                ? "接續自動結束的位置" : "藍方籃框正前方、車尾靠牆，現在的車頭 = 前方");
        telemetry.addLine("LT 吸球   RT 射球   LB 吐球");
        telemetry.addLine("A 目前車頭當前方   B 鎖定車頭方向   Y 換視角");
        if (pathCorrection) telemetry.addLine("START 之後按 X = 路線修正 開 / 關");
        telemetry.addLine("十字鍵 = 飛輪轉速（上下 100、左右 50）   BACK = 改回依距離");
        swerve.addTelemetry(telemetry);
    }

    @Override
    public void Start() {
        // 2-5 駕駛的前方
        if (!swerve.wasStartPoseFromAuto()) {
            driverForwardRad = swerve.getHeading();
        } else if (alliance == Alliance.BLUE) {
            driverForwardRad = Math.toRadians(TeleOpStartConstants.kBlueForwardHeadingDeg);
        } else {
            driverForwardRad = Math.toRadians(TeleOpStartConstants.kRedForwardHeadingDeg);
        }
        drive.setDriverForward(driverForwardRad);

        // 2-6 限制器與計時重新開始
        drive.reset();
        feeding = false;
        shootTimer.reset();
        launchTimer.reset();
        launching = true;
    }

    // =====================================================================
    // 3. 每圈流程（Loop）
    // =====================================================================

    @Override
    public void Loop() {
        swerve.periodic();   // ! 要在最前面：後面用的都是這一圈的感測器值
        shotLogs.forEach(ShotLog::recordIfAsked);
        LiveTune.apply();

        boolean testing = shots.isTesting();
        boolean ltPressed = gamepad1.left_trigger > kTriggerPressed;
        boolean rtPressed = gamepad1.right_trigger > kTriggerPressed;
        updateShooter(testing);
        updateFeeding(ltPressed, rtPressed);
        updateIntake(ltPressed, rtPressed);
        handleDriverButtons();
        handleRpmButtons(testing);
        updateDrive();
        updateSpeedRecord();

        if (LiveTune.isWatched()) LiveTune.publish(liveView()); // 有開電腦網頁才送
        if (Debug.isLogCycle()) updateTelemetry();              // 10 Hz
    }

    /** 飛輪與砲台：不用按鍵，每圈自動 */
    private void updateShooter(boolean testing) {
        for (int i = 0; i < flywheels.size(); i++) {
            Flywheel wheel = flywheels.get(i);
            if (testing) {
                // * 共用送球輪，兩顆一起出去，所以沒在量的那座也要轉（用它自己的試射轉速）
                wheel.spinAt(shotLogs.get(i).getTestRpm());
            } else if (flywheelMode == 2) {
                wheel.stopWheel();                               // 即時調整選「關」
            } else if (flywheelMode == 1) {
                wheel.spinAt(fixedRpm);                          // 即時調整選「固定轉速」
            } else if (aim.hasDistance()) {
                wheel.spinByDistance();                          // 知道距離 → 查表決定轉速
            } else {
                wheel.spinAt(FlywheelConstants.kNoTargetRpm);    // 不知道距離 → 固定轉速
            }
        }
        for (int i = 0; i < turrets.size(); i++) {
            if (turretMode == kTurretAim || testing) {
                turrets.get(i).autoAim();
            } else if (turretMode == kTurretMeasure + i) {
                turrets.get(i).runToPosition(servoPosition);     // 即時調整選「量伺服」
            } else {
                turrets.get(i).turnOff();                        // 即時調整選「停住」，或正在量另一座
            }
        }
    }

    /** 什麼時候可以開始送球；開始之後要放開 RT 才會停 */
    private void updateFeeding(boolean ltPressed, boolean rtPressed) {
        if (!rtPressed || ltPressed || isTurretSwinging()) {
            feeding = false;
            shootTimer.reset();
        } else if (isReadyToShoot()) {
            feeding = true;
        } else if (shootTimer.seconds() > kShootMaxWaitSec) {
            feeding = true;                                     // 等太久 → 照樣送
        }
    }

    /** true = 有砲台轉到底，正在繞一大圈回來：這時送球會往旁邊飛；轉不到、卡住時不算，照樣讓人射 */
    private boolean isTurretSwinging() {
        for (Turret t : turrets) if (t.isAiming() && !t.isBlocked() && Math.abs(t.getMissDeg()) < 1.0 && !t.isAtTarget(kSwingDeg)) return true;
        return false;
    }

    /** true = 每一座的飛輪與砲台都好了；雙砲台共用送球輪，只有一座好也不能送 */
    private boolean isReadyToShoot() {
        for (Flywheel wheel : flywheels) if (!wheel.isAtSpeed()) return false;
        for (Turret t : turrets) if (!t.isAtTarget(aim.getReadyToleranceDeg())) return false;
        return true;
    }

    /** 進球：LT > RT > LB > 都沒按 */
    private void updateIntake(boolean ltPressed, boolean rtPressed) {
        if (ltPressed) {
            intake.setMode(Intake.Mode.INTAKE);                 // LT：吸球
        } else if (rtPressed && feeding) {
            intake.setMode(Intake.Mode.SHOOT);                  // RT：準備好了，送球
        } else if (rtPressed) {
            intake.setMode(Intake.Mode.IDLE);                   // RT：還在等飛輪與砲台
        } else if (gamepad1.left_bumper) {
            intake.setMode(Intake.Mode.OUT);                    // LB：吐球
        } else {
            intake.setMode(Intake.Mode.IDLE);                   // 都沒按：滾輪慢轉
        }
    }

    /** 底盤：搖桿 → 速度 → 四顆輪子 */
    private void updateDrive() {
        // ! Pinpoint 斷線時朝向停在舊值，鎖車頭會以為一直沒修好而讓車子自轉不停，所以先解除
        if (swerve.isPoseLost()) drive.resetHeadingHold();

        // ! FTC 搖桿：往前推 = 負值、往右推 = 正值，
        // ! 而底盤座標是「往前、往左、逆時針」為正，所以三個軸都要加負號
        drive.update(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x,
                fieldRelative, swerve.getHeading(),
                swerve.getVelXMps(), swerve.getVelYMps(), swerve.getVelOmegaRadPerSec());
        // ! 位置不能相信時不修正，直接退回一般手動；按 A 確認之後才恢復
        if (pathCorrection && pathCorrectionOn && fieldRelative && !swerve.isPoseBroken()) {
            Pose2d pose = swerve.getPose();
            drive.correctPath(pose.getX(), pose.getY(), swerve.getVelXMps(), swerve.getVelYMps());
        } else {
            drive.resetPath();
        }
        swerve.drive(drive.vxMps, drive.vyMps, drive.omegaRadPerSec, fieldRelative,
                drive.getControlDtSec());
        aim.setParked(drive.vxMps == 0.0 && drive.vyMps == 0.0 && Math.abs(gamepad1.right_stick_x) < 0.1
                && swerve.getSpeedMps() < kParkedMps && Math.abs(swerve.getVelOmegaRadPerSec()) < kParkedRadPerSec);

        if (swerve.wasStartPoseFromAuto()) swerve.savePoseForTeleOp();
    }

    /** 最高速與起步加速時間 */
    private void updateSpeedRecord() {
        double speedMps = swerve.getSpeedMps();
        maxSpeedMps = Math.max(maxSpeedMps, speedMps);
        // ! Pinpoint 斷線時車速會變成 0，不能當成停著，不然接回來會記到假的超快成績
        if (swerve.isPoseLost() || (drive.vxMps == 0.0 && drive.vyMps == 0.0)) {
            launching = !swerve.isPoseLost() && speedMps < kStillMps;   // 沒推搖桿：停著才能開始下一次
            launchTimer.reset();
        } else if (launching && speedMps >= kLaunchMps) {
            launching = false;
            lastLaunchSec = launchTimer.seconds();
            if (bestLaunchSec == 0.0 || lastLaunchSec < bestLaunchSec) bestLaunchSec = lastLaunchSec;
        }
    }

    /** 手把 1：都只在按下的瞬間算一次 */
    private void handleDriverButtons() {
        // A：目前車頭 = 駕駛的前方
        // ! Start + A 是 Driver Station 指定手把的組合鍵，不能當成重設
        if (gamepad1.aWasPressed() && !gamepad1.start) {
            Pose2d pose = swerve.getPose();
            if (swerve.isHeadingBroken()) {
                swerve.resetOdometry(new Pose2d(pose.getX(), pose.getY(), driverForwardRad));
            } else {
                driverForwardRad = pose.getHeading();
                if (swerve.isPoseBroken()) swerve.resetOdometry(pose);
            }
            drive.setDriverForward(driverForwardRad);
            drive.reset();   // ! 座標換了，記住的速度與鎖定方向都要清掉，不然車子會往舊方向衝
        }

        // B：車頭鎖定
        if (gamepad1.bWasPressed() && !gamepad1.start) {
            drive.toggleHeadingHold();
        }

        // Y：場地視角 / 車頭視角
        if (gamepad1.yWasPressed()) {
            fieldRelative = !fieldRelative;
            drive.reset();
        }

        // X：路線修正
        if (pathCorrection && gamepad1.xWasPressed()) {
            pathCorrectionOn = !pathCorrectionOn;
        }

    }

    /** 十字鍵：飛輪轉速；按住 RB 時改成速度上限 */
    private void handleRpmButtons(boolean testing) {
        // ! 每個鍵都要每圈讀掉，不然沒用到的那次會留到下一次才算
        int upDown = 0, leftRight = 0;
        if (gamepad1.dpadUpWasPressed()) upDown++;
        if (gamepad1.dpadDownWasPressed()) upDown--;
        if (gamepad1.dpadRightWasPressed()) leftRight++;
        if (gamepad1.dpadLeftWasPressed()) leftRight--;
        boolean byDistance = gamepad1.backWasPressed();

        double stepRpm = upDown * kBigRpmStep + leftRight * kSmallRpmStep;
        if (gamepad1.right_bumper) {
            drive.changeDriveSpeedPercent(leftRight * OIConstants.kSpeedStepPercent);
            drive.changeTurnSpeedPercent(upDown * OIConstants.kSpeedStepPercent);
        } else if (testing) {
            if (stepRpm != 0.0) shots.setTestRpm(shots.getTestRpm() + stepRpm);
        } else if (stepRpm != 0.0) {
            // 從現在的轉速開始加減，不會突然跳到上次的固定值
            if (flywheelMode != 1 && flywheel.getTargetRpm() > 0.0) fixedRpm = Math.rint(flywheel.getTargetRpm());
            fixedRpm = SwerveMath.clamp(fixedRpm + stepRpm, 0.0, 6000.0);
            flywheelMode = 1;
        } else if (byDistance) {
            flywheelMode = 0;
        }
    }

    /** 兩座一起開始 / 結束，換邊才不會停下來 */
    private void setTesting(boolean on) {
        shotLogs.forEach(log -> log.setTesting(on));
    }

    private void selectShotSide(int side) {
        shotSide = side;
        shots = shotLogs.get(side);
        shots.show("");
    }

    // =====================================================================
    // 4. 結束
    // =====================================================================

    @Override
    public void Stop() {
        PanelsView.stop();
        LiveTune.end();
        if (swerve != null) {
            swerve.stopModules();
        }
    }

    // =====================================================================
    // 5. Telemetry
    // =====================================================================

    /** 只在 Debug.isLogCycle() 時呼叫：OpObject 已先 clear，SDK 會在 loop() 結束後自動 update */
    private void updateTelemetry() {
        // 5-0 實測
        shots.addTelemetry(telemetry, twoShooters ? " 砲台" + sideName(shotSide) : "");

        // 5-1 機構
        telemetry.addData("聯盟", alliance == Alliance.BLUE ? "藍" : "紅");
        telemetry.addData("進球", intake.getMode() + (feeding ? "（送球中）" : isTurretSwinging() ? "（砲台在繞圈，先不送）" : ""));
        if (twoShooters) {
            telemetry.addData("雙砲台", twoPoints ? "雙點，隔 %.1f cm" : "單點", DistanceUnit.INCH.toCm(pairGapInches));
        }
        if (!aim.hasDistance()) {
            telemetry.addLine("! 不知道目標距離，飛輪用固定轉速：檢查 Pinpoint");
        } else {
            String trim = twoShooters ? String.format("A %.2f°、B %.2f°", turretTrimDeg, secondTrimDeg)
                    : String.format("%.2f°", turretTrimDeg);
            telemetry.addData("目標角度修正", "%s，這裡容許 ±%.1f°", trim, aim.getOpeningToleranceDeg());
        }

        for (int i = 0; i < turrets.size(); i++) {
            Turret one = turrets.get(i);
            if (one.canTune()) telemetry.addData("砲台編碼器原始角度" + sideName(i), "%.1f°，線已經繞 %.0f°", one.getRawDeg(), one.getAngleDeg());
            double missDeg = one.getMissDeg();
            if (Math.abs(missDeg) > 0.5) {
                telemetry.addLine(String.format("! 砲台%s 轉不到：車頭往%s轉 %.0f°",
                        sideName(i), missDeg > 0 ? "左" : "右", Math.abs(missDeg)));
            }
        }
        for (int i = 0; i < flywheels.size(); i++) {
            Flywheel wheel = flywheels.get(i);
            telemetry.addData("飛輪" + sideName(i) + (i == 0 ? "（十字鍵調，BACK 依距離）" : ""),
                    flywheelMode == 2 ? "關" : String.format("%s %.0f RPM，實際 %.0f",
                            flywheelMode == 1 ? "固定" : "依距離", wheel.getTargetRpm(), wheel.getCurrentRpm()));
        }

        // 5-2 底盤
        telemetry.addLine(fieldRelative ? "場地視角（Y 換成車頭視角）" : "車頭視角（Y 換成場地視角）");
        telemetry.addData("速度上限", "平移 %.0f%%   旋轉 %.0f%%",
                drive.getDriveSpeedPercent(), drive.getTurnSpeedPercent());
        telemetry.addData("車頭鎖定", !drive.isHeadingHoldEnabled() ? "關（按 B 開啟）"
                : drive.isHoldingHeading()
                        ? String.format("鎖在 %.0f°", Math.toDegrees(drive.getHoldTargetRad()))
                        : "開（旋轉中，停下來才鎖）");
        if (pathCorrection) {
            telemetry.addData("路線修正", !pathCorrectionOn ? "關（按 X 開啟）"
                    : !fieldRelative ? "關（車頭視角不能用，按 Y 換回）"
                    : swerve.isPoseBroken() ? "關（Pinpoint 斷線過，按 A 恢復）" : "開（按 X 關閉）");
        }
        telemetry.addData("最高速", "%.2f m/s", maxSpeedMps);
        telemetry.addData("0 → " + kLaunchMps + " m/s", lastLaunchSec == 0.0 ? "還沒跑到（平移上限 90% 以上，停好再推到底）"
                : String.format("這次 %.2f s，最快 %.2f s", lastLaunchSec, bestLaunchSec));
        // ! 斷線那段時間車頭轉了多少沒有人知道，只能請駕駛擺正後重設（只掉里程輪線時車頭沒有歪，不用提醒）
        if (swerve.isHeadingBroken() && !swerve.isPoseLost()) {
            telemetry.addLine("! Pinpoint 斷線過，方向可能歪了：先停下來，車頭擺正，再按 A");
        } else if (swerve.isPoseBroken() && !swerve.isPoseLost()) {
            telemetry.addLine("! 里程輪斷線過，砲台先停住：按 A 恢復瞄準");
        }
        swerve.addTelemetry(telemetry);
        PanelsView.publish(swerve, Math.hypot(drive.vxMps, drive.vyMps), null);
    }

    /** 雙砲台時是 " A"、" B"，單砲台是空字串 */
    private String sideName(int side) {
        return !twoShooters ? "" : side == 0 ? " A" : " B";
    }

    // =====================================================================
    // 6. 即時調整（電腦網頁上的滑桿與按鈕）
    // =====================================================================

    /** 裡面每一行 = 網頁上的一個滑桿或一排按鈕 */
    private void registerLiveTune() {
        LiveTune.begin();
        registerShootTune();
        registerTurretTune();
        registerDriveTune();
        registerModeTune();
        registerFineTune();
        LiveTune.action("pose", 3, v -> placeRobot(v[0], v[1], v[2]));   // 在網頁的場地圖上拖車子
        registerShotTune();
    }

    /** 6-1 射球：射偏了調這一頁 */
    private void registerShootTune() {
        LiveTune.number("射球", "rpmOffset", "依距離時再加", "RPM", -500, 500, 25, Flywheel::getRpmOffset, Flywheel::setRpmOffset)
                .constant("FlywheelConstants", "kRpmOffset", FlywheelConstants.kRpmOffset).hint("射太短 → 加；射太遠 → 減");
        LiveTune.choice("射球", "flywheelMode", "轉速", new String[]{"依距離", "固定", "關"}, () -> flywheelMode, v -> flywheelMode = (int) v);
        LiveTune.number("射球", "fixedRpm", "固定轉速", "RPM", 0, 6000, 25, () -> fixedRpm, v -> fixedRpm = v)
                .hint("轉速選「固定」才會用");
        LiveTune.number("射球", "flightSec", "球飛行時間", "s", 0, 1.5, 0.02, aim::getFlightSec, aim::setFlightSec)
                .constant("AimConstants", "kBallFlightSec", AimConstants.kBallFlightSec)
                .hint("離 124 cm 時；邊跑邊射，球往車子跑的方向偏 → 加，往反方向 → 減");
        if (!twoShooters) return;
        LiveTune.choice("射球", "pairPoints", "瞄準方式", new String[]{"單點", "雙點"},
                () -> twoPoints ? 1 : 0, v -> aim.setPair(twoPoints = v == 1, pairGapInches))
                .hint("單點 = 都瞄截面積中心；要固定下來改 kPairTwoPoints");
        LiveTune.number("射球", "pairGap", "雙點間距", "in", 0, 10, 0.1,
                () -> pairGapInches, v -> aim.setPair(twoPoints, pairGapInches = v))
                .constant("AimConstants", "kPairGapInches", AimConstants.kPairGapInches).hint("離截面積中心左右各一半");
    }

    /** 6-2 砲台 */
    private void registerTurretTune() {
        boolean isServo = turret.getConfig().type == TurretConstants.Type.SERVO;
        String[] modes = !isServo ? new String[]{"停住", "自動瞄準"}
                : twoShooters ? new String[]{"停住", "自動瞄準", "量伺服 A", "量伺服 B"}
                : new String[]{"停住", "自動瞄準", "量伺服"};
        LiveTune.choice("砲台", "autoAim", "砲台", modes, () -> turretMode, v -> setTurretMode((int) v));

        if (twoShooters) {
            trimSlider("偏差", "turretTrim", "A 目標角度修正", () -> turretTrimDeg, this::setTrim,
                    "kPairAAngleTrimDeg", TurretConstants.kPairAAngleTrimDeg, "每個方向都偏一樣多：球偏右 → 加；偏左 → 減");
            trimSlider("偏差", "secondTrim", "B 目標角度修正", () -> secondTrimDeg, this::setSecondTrim,
                    "kSecondAngleTrimDeg", TurretConstants.kSecondAngleTrimDeg, "只動 B：球偏右 → 加；偏左 → 減");
        } else {
            trimSlider(isServo ? "砲台" : "瞄準", "turretTrim", "目標角度修正", () -> turretTrimDeg, this::setTrim,
                    "kAngleTrimDeg", TurretConstants.kAngleTrimDeg, "每個方向都偏一樣多：球偏右 → 加；偏左 → 減");
        }
        if (isServo) registerServoTune();
        else registerCrTune();
    }

    private void setTurretMode(int mode) {
        if (mode >= kTurretMeasure && mode != turretMode) {   // 從現在的位置開始，不會跳
            double position = turrets.get(mode - kTurretMeasure).getPosition();
            if (!Double.isNaN(position)) servoPosition = position;
        }
        turretMode = mode;
    }

    private static void trimSlider(String page, String key, String label, DoubleSupplier get, DoubleConsumer set,
                                   String constant, double saved, String hint) {
        LiveTune.number(page, key, label, "°", -kMaxTrimDeg, kMaxTrimDeg, kTrimStepDeg, get, set)
                .constant("TurretConstants", constant, saved).hint(hint);
    }

    /** 6-3 翹頭與電壓 */
    private void registerDriveTune() {
        LiveTune.number("翹頭", "maxDecel", "煞車與急轉力道", "m/s²", 2, 9, 0.5, () -> drive.maxDecelMps2, v -> drive.maxDecelMps2 = v)
                .constant("OIConstants", "kTeleMaxDecelMps2", OIConstants.kTeleMaxDecelMps2).hint("放開或急轉時抬頭 → 減；停不下來 → 加");
        LiveTune.number("翹頭", "maxAccel", "起步與反向力道", "m/s²", 2, 9, 0.5, () -> drive.maxAccelMps2, v -> drive.maxAccelMps2 = v)
                .constant("OIConstants", "kTeleMaxAccelMps2", OIConstants.kTeleMaxAccelMps2).hint("起步或全速反向時抬頭 → 減；覺得鈍 → 加");
        LiveTune.number("翹頭", "startPush", "起步推力上限", "功率", 0.3, 1, 0.05, () -> startPushPower, v -> swerve.setStartPushPower(startPushPower = v))
                .constant("OIConstants", "kTeleMaxPushPower", OIConstants.kTeleMaxPushPower).hint("起步時電壓掉太多 → 減；1 = 不限制");
    }

    /** 6-4 模式 */
    private void registerModeTune() {
        LiveTune.choice("模式", "alliance", "聯盟", new String[]{"藍方", "紅方"}, () -> alliance.ordinal(), v -> {
            alliance = Alliance.values()[(int) v];
            aim.setAlliance(alliance);
        });
        LiveTune.choice("模式", "fieldRelative", "開車方式", new String[]{"車頭", "場地"}, () -> fieldRelative ? 1 : 0, v -> {
            if (fieldRelative == (v == 1)) return;
            fieldRelative = v == 1;
            drive.reset();
        });
        LiveTune.choice("模式", "headingHold", "鎖車頭", new String[]{"關", "開"}, () -> drive.isHeadingHoldEnabled() ? 1 : 0, v -> {
            if (drive.isHeadingHoldEnabled() != (v == 1)) drive.toggleHeadingHold();
        });
        if (pathCorrection) {
            LiveTune.choice("模式", "pathCorrection", "路線修正", new String[]{"關", "開"}, () -> pathCorrectionOn ? 1 : 0, v -> pathCorrectionOn = v == 1);
        }
        LiveTune.number("模式", "drivePercent", "平移速度", "%", OIConstants.kSpeedMinPercent, OIConstants.kSpeedMaxPercent, OIConstants.kSpeedStepPercent,
                drive::getDriveSpeedPercent, v -> drive.changeDriveSpeedPercent(v - drive.getDriveSpeedPercent()));
        LiveTune.number("模式", "turnPercent", "旋轉速度", "%", OIConstants.kSpeedMinPercent, OIConstants.kSpeedMaxPercent, OIConstants.kSpeedStepPercent,
                drive::getTurnSpeedPercent, v -> drive.changeTurnSpeedPercent(v - drive.getTurnSpeedPercent()));
    }

    /** 6-5 細調：進球的滾輪功率，還有 PID（平常用調參網頁自動調，這裡只給臨時微調） */
    private void registerFineTune() {
        boolean isServo = turret.getConfig().type == TurretConstants.Type.SERVO;
        LiveTune.number("細調", "shootPower", "射球時送球輪", "功率", 0.2, 1, 0.05, () -> Intake.Mode.SHOOT.feederPower,
                v -> intake.setPower(Intake.Mode.SHOOT, Intake.Mode.SHOOT.rollerPower, v))
                .constant("IntakeConstants", "kShootFeederPower", IntakeConstants.kShootFeederPower).hint("越小，每顆球隔越久");
        LiveTune.number("細調", "intakePower", "吸球滾輪", "功率", 0.2, 1, 0.05, () -> Intake.Mode.INTAKE.rollerPower,
                v -> intake.setPower(Intake.Mode.INTAKE, v, Intake.Mode.INTAKE.feederPower))
                .constant("IntakeConstants", "kIntakeRollerPower", IntakeConstants.kIntakeRollerPower);
        LiveTune.number("細調", "idlePower", "平常慢轉", "功率", 0, 1, 0.05, () -> Intake.Mode.IDLE.rollerPower,
                v -> intake.setPower(Intake.Mode.IDLE, v, Intake.Mode.IDLE.feederPower))
                .constant("IntakeConstants", "kIdleRollerPower", IntakeConstants.kIdleRollerPower).hint("球會掉出來 → 加");
        if (!isServo) {
            gainSlider("turretP", "砲台 P", 5, 0.02, turretGains, 0, "TurretConstants", "kP", TurretConstants.kP);
            gainSlider("turretD", "砲台 D", 0.5, 0.005, turretGains, 1, "TurretConstants", "kD", TurretConstants.kD);
            gainSlider("turretF", "砲台 F", 0.3, 0.005, turretGains, 2, "TurretConstants", "kF", TurretConstants.kF);
            gainSlider("turretV", "砲台 V", 0.3, 0.005, turretGains, 3, "TurretConstants", "kV", TurretConstants.kV);
            gainSlider("turretDeadbandDeg", "砲台死區", 5, 0.1, turretGains, 4, "TurretConstants", "kDeadbandDeg", TurretConstants.kDeadbandDeg);
            gainSlider("turretMaxPower", "砲台功率上限", 1, 0.05, turretGains, 5, "TurretConstants", "kMaxPower", TurretConstants.kMaxPower);
        }
        gainSlider("flywheelP", "飛輪 P", 500, 5, flywheelGains, 0, "FlywheelConstants", "kP", FlywheelConstants.kP);
        gainSlider("flywheelF", "飛輪 F", 25, 0.02, flywheelGains, 1, "FlywheelConstants", "kF", FlywheelConstants.kF);
    }

    /** 6-6 實測 */
    private void registerShotTune() {
        LiveTune.choice("實測", "testing", "實測", new String[]{"關", "開"}, () -> shots.isTesting() ? 1 : 0, v -> setTesting(v == 1));
        if (twoShooters) {
            LiveTune.choice("實測", "shotSide", "量哪一座", new String[]{"砲台 A", "砲台 B"}, () -> shotSide, v -> selectShotSide((int) v));
        }
        LiveTune.number("實測", "testRpm", "轉速", "RPM", 0, 6000, 1, shots::getTestRpm, shots::setTestRpm);
        LiveTune.action("shotAdd", 1, v -> shots.askRecord());
        LiveTune.action("shotRemove", 1, v -> {   // v = 第幾號
            shots.remove((int) v[0]);
            shots.show("刪掉第 " + (int) v[0] + " 號，按「復原」可以拿回來");
        });
        LiveTune.action("shotUndo", 1, v -> {
            shots.undo();
            shots.show("拿回來了");
        });
        LiveTune.action("shotClear", 1, v -> {
            shots.clear();
            shots.show("重新開始，舊的檔案另外留著");
        });
        LiveTune.action("shotUse", 1, v -> shots.useFit());
        LiveTune.action("shotApply", 1, v -> {
            if (!shots.apply()) return;
            setTesting(false);
            flywheelMode = 0;
            turretMode = kTurretAim;
        });
        LiveTune.action("shotReset", 1, v -> ShotLog.resetToConstants());
    }

    /** SERVO 型砲台：先用「伺服位置」找出三個數字，再填進下面三個滑桿 */
    private void registerServoTune() {
        LiveTune.number("砲台", "servoPosition", "伺服位置", "position", 0, 1, 0.005, () -> servoPosition, v -> servoPosition = v)
                .hint("選「量伺服」才會轉；快到底時一次按一格");
        LiveTune.number("砲台", "turretCenter", twoShooters ? "A 正前方" : "正前方", "position", 0, 1, 0.005, () -> servoCenter, v -> turret.setServo(servoCenter = v, servoLeadSec))
                .constant("TurretConstants", "kCenterPosition", TurretConstants.kCenterPosition).hint("砲台朝車頭時的伺服位置；差一點點用「目標角度修正」");
        if (twoShooters) {
            LiveTune.number("砲台", "secondCenter", "B 正前方", "position", 0, 1, 0.005, () -> secondCenter, v -> turrets.get(1).setServo(secondCenter = v, servoLeadSec))
                    .constant("TurretConstants", "kSecondCenterPosition", TurretConstants.kSecondCenterPosition);
        }
        LiveTune.number("砲台", "turretRange", "伺服全程", "°", 280, 400, 1, () -> servoRangeDeg, v -> {
                    servoRangeDeg = v;
                    turrets.forEach(t -> t.setServoRange(v));
                })
                .constant("TurretConstants", "kServoRangeDeg", TurretConstants.kServoRangeDeg).hint("正前方準、轉越多偏越多才調：轉不夠 → 減；轉過頭 → 加");
        LiveTune.number("砲台", "turretMin", "最小", "position", 0, 1, 0.005, () -> servoMin, v -> setServoEnds(v, servoMax))
                .constant("TurretConstants", "kMinPosition", TurretConstants.kMinPosition).hint("線拉緊之前，伺服位置最小到哪裡");
        LiveTune.number("砲台", "turretMax", "最大", "position", 0, 1, 0.005, () -> servoMax, v -> setServoEnds(servoMin, v))
                .constant("TurretConstants", "kMaxPosition", TurretConstants.kMaxPosition).hint("線拉緊之前，伺服位置最大到哪裡");
        LiveTune.number("砲台", "turretLead", "提前量", "s", 0, 0.3, 0.01, () -> servoLeadSec, v -> {
                    turret.setServo(servoCenter, servoLeadSec = v);
                    if (twoShooters) turrets.get(1).setServo(secondCenter, v);
                })
                .constant("TurretConstants", "kServoLeadSec", TurretConstants.kServoLeadSec).hint("邊跑時砲台落後 → 加；超前 → 減");
    }

    /** CR 型砲台：只有零點；砲台選「停住」用手轉，看畫面上的「編碼器原始角度」 */
    private void registerCrTune() {
        offsetSlider("turretOffset", twoShooters ? "A 零點" : "零點", 0, "kEncoderOffsetDeg", TurretConstants.kEncoderOffsetDeg, "砲台朝車頭時的原始角度");
        if (twoShooters) offsetSlider("secondOffset", "B 零點", 1, "kSecondEncoderOffsetDeg", TurretConstants.kSecondEncoderOffsetDeg, "B 朝車頭時的原始角度");
    }

    private void offsetSlider(String key, String label, int index, String constant, double saved, String hint) {
        LiveTune.number("砲台", key, label, "°", 0, 360, 0.5, () -> turretOffsetDeg[index], v -> {
            turretOffsetDeg[index] = v;
            turrets.get(index).setRange(v, TurretConstants.kMinAngleDeg, TurretConstants.kMaxAngleDeg);
        }).constant("TurretConstants", constant, saved).hint(hint);
    }

    private void setTrim(double trimDeg) {
        turretTrimDeg = trimDeg;
        turret.setAngleTrim(trimDeg);
    }

    private void setSecondTrim(double trimDeg) {
        secondTrimDeg = trimDeg;
        turrets.get(1).setAngleTrim(trimDeg);
    }

    private void setServoEnds(double min, double max) {
        servoMin = min;
        servoMax = max;
        turrets.forEach(t -> t.setServoEnds(min, max));
    }

    private void gainSlider(String key, String label, double max, double step, double[] gains, int index, String where, String constant, double saved) {
        LiveTune.number("細調", key, label, "", 0, max, step, () -> gains[index], v -> {
            gains[index] = v;
            if (gains == turretGains) {
                turrets.forEach(t -> {
                    t.setGains(gains[0], gains[1], gains[2], gains[3]);
                    t.setLimits(gains[4], gains[5]);
                });
            } else flywheels.forEach(wheel -> wheel.setPidf(gains[0], gains[1]));
        }).constant(where, constant, saved);
    }

    /**
     * 告訴程式車子現在在場地的哪裡（單位 in、deg）
     * ! 只跑手動、沒接自動時，程式以為車子在 TeleOpStartConstants 的位置，沒有真的擺在那裡就會瞄錯地方
     */
    private void placeRobot(double xInches, double yInches, double headingDeg) {
        double headingRad = Math.toRadians(headingDeg);
        if (!swerve.isHeadingBroken()) {
            driverForwardRad = SwerveMath.angleWrapRad(driverForwardRad + headingRad - swerve.getHeading());
        }
        swerve.resetOdometry(new Pose2d(DistanceUnit.INCH.toMeters(xInches), DistanceUnit.INCH.toMeters(yInches), headingRad));
        shotLogs.forEach(ShotLog::markPlaced);
        drive.setDriverForward(driverForwardRad);
        drive.reset();
    }

    /** 網頁畫圖用的數字 */
    private Map<String, double[]> liveView() {
        Map<String, double[]> view = new HashMap<>();
        Pose2d pose = swerve.getPose();
        double x = DistanceUnit.METER.toInches(pose.getX()), y = DistanceUnit.METER.toInches(pose.getY());
        view.put("pose", new double[]{x, y, Math.toDegrees(pose.getHeading()), swerve.getSpeedMps(),
                swerve.isPoseLost() ? 1 : 0, swerve.isPoseBroken() ? 1 : 0});
        double[] wheels = new double[8];   // 每顆輪子：角度、功率
        for (int i = 0; i < 4; i++) {
            wheels[2 * i] = Math.toDegrees(swerve.getModule(i).getAngleRad());
            wheels[2 * i + 1] = swerve.getModule(i).getLastDrivePower();
        }
        view.put("wheels", wheels);
        view.put("turret", turretView(turret));
        if (twoShooters) view.put("turret2", turretView(turrets.get(1)));
        for (int i = 0; i < flywheels.size(); i++) {
            Flywheel wheel = flywheels.get(i);
            view.put(i == 0 ? "flywheel" : "flywheel2", new double[]{wheel.getTargetRpm(),
                    wheel.isConnected() ? wheel.getCurrentRpm() : Double.NaN});
        }
        int half = AimTarget.pickHalf(x, aim.getHalf());
        double[] left = AimTarget.openingInHalf(alliance, -1), right = AimTarget.openingInHalf(alliance, 1);
        view.put("goals", new double[]{left[0], left[1], right[0], right[1], half});
        view.put("fit", new double[]{shots.fitHere(),
                aim.getOpeningToleranceDeg(new AimTarget.RobotState(x, y, pose.getHeading()))});
        boolean applied = shots.isApplied() && flywheelMode == 0 && turretMode == kTurretAim;
        view.put("shotState", new double[]{applied ? 1 : 0, shots.isInstalled() ? 1 : 0,
                shotLogs.get(0).size(), twoShooters ? shotLogs.get(1).size() : 0});
        view.put("size", new double[]{
                DistanceUnit.METER.toInches(DriveConstants.kWheelBaseMeters),
                DistanceUnit.METER.toInches(DriveConstants.kTrackWidthMeters),
                DriveConstants.kPhysicalMaxSpeedMetersPerSecond, AimConstants.kLineHalfInches,
                DistanceUnit.METER.toInches(DriveConstants.kRobotLengthMeters),
                DistanceUnit.METER.toInches(DriveConstants.kRobotWidthMeters)});
        return view;
    }

    /**
     * 一座砲台（in、deg）
     * ! 網頁照順序讀，不能換位置
     */
    private static double[] turretView(Turret turret) {
        boolean aiming = turret.isAiming();
        double[] point = turret.getTarget().getPoint(), drift = turret.getTarget().getDrift();
        return new double[]{
                turret.getConfig().offsetXInches, turret.getConfig().offsetYInches,         // 轉軸
                Math.IEEEremainder(turret.getAngleDeg(), 360.0), aiming ? turret.getTargetDeg() : Double.NaN,          // 現在、目標
                TurretConstants.kReadyToleranceDeg, turret.isBlocked() ? 1 : 0,             // 差幾度算瞄準、卡住
                aiming ? point[0] : Double.NaN, aiming ? point[1] : Double.NaN,             // 瞄準點
                aiming ? turret.getTarget().getDistanceInches() : Double.NaN,               // 球要飛多遠
                aiming ? drift[0] : 0.0, aiming ? drift[1] : 0.0,                           // 球被車速帶走多遠
                aiming ? turret.getMissDeg() : 0.0};                                        // 轉不到時車頭要轉幾度
    }
}
