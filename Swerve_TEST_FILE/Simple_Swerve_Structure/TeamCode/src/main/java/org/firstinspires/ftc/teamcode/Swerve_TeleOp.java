package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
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
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.AimConstants.AimMode;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;

/**
 * 手動：底盤 + 進球 + 飛輪 + 砲台
 *
 * <pre>
 *   手把 1
 *   左 / 右搖桿     平移 / 旋轉
 *   LT              吸球（最優先）
 *   RT              射球：飛輪、砲台準備好才送球，最多等 kShootMaxWaitSec
 *   LB              吐球
 *   A               目前車頭 = 駕駛的前方
 *   B               車頭鎖定 開 / 關（INIT 時：選紅方）
 *   X               路線修正 開 / 關，只有 Swerve_PathTeleOp 有（INIT 時：選藍方）
 *   Y               場地視角 / 車頭視角
 *   十字鍵 ← / →    平移速度 -/+；按住 RB 改旋轉速度
 *   十字鍵 ↓        速度紀錄歸零
 *
 *   手把 2
 *   十字鍵          瞄準點往 裡 / 外 / 左 / 右 移
 *   X               換瞄法：瞄點 → 瞄線 → 最長線 → 正射影
 *   Y               實測 開始 / 結束
 *   L3 / R3         飛輪轉速 - / +（改成固定轉速）；實測中：試射轉速 - / +
 *   B               飛輪改回依距離
 *   A               實測中：記下這一筆（車子要停著）
 * </pre>
 */
@TeleOp(name = "Swerve_TeleOp", group = "Swerve")
public class Swerve_TeleOp extends OpObject {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 小參數（鎖死，不調）
    private static final double kTriggerPressed = 0.5;     // 板機按超過一半才算
    private static final double kShootMaxWaitSec = 0.7;    // RT 按住這麼久還沒準備好就直接射
    private static final double kStillMps = 0.05;          // 比這慢算停著
    private static final double kLaunchMps = 1.8;          // 量「從停著加速到這個速度」花多久
    private static final double kTestRpmStep = 25.0;       // 實測中 手把 2 L3 / R3 按一下
    private static final double kManualRpmStep = 100.0;    // 平常 手把 2 L3 / R3 按一下
    private static final double kNudgeInches = 0.5;        // 手把 2 十字鍵按一下

    // 1-2 底盤
    private SwerveSubsystem swerve;
    private final JoystickDrive drive = new JoystickDrive();
    private boolean fieldRelative = true;      // true = 場地視角
    private double driverForwardRad = 0.0;     // 搖桿往前對應的場地方向
    protected boolean pathCorrection = false;  // true = 這個 OpMode 有路線修正
    private boolean pathCorrectionOn = true;

    // 1-3 機構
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
    private static final int kTurretStop = 0, kTurretAim = 1, kTurretMeasure = 2;
    private int turretMode = kTurretAim;                          // 停住、自動瞄準、量伺服（SERVO 型才有）
    private int flywheelMode = 0;                                 // 0 = 依距離，1 = 固定轉速，2 = 關
    private double fixedRpm = FlywheelConstants.kNoTargetRpm;
    private final double[] turretGains = {TurretConstants.kP, TurretConstants.kD, TurretConstants.kF, TurretConstants.kV,
            TurretConstants.kDeadbandDeg, TurretConstants.kMaxPower};
    private double servoCenter = TurretConstants.kCenterPosition, servoLeadSec = TurretConstants.kServoLeadSec;   // SERVO 型砲台
    private double servoMin = TurretConstants.kMinPosition, servoMax = TurretConstants.kMaxPosition;
    private double servoPosition = TurretConstants.kCenterPosition;   // 量伺服時要轉到哪裡
    private final double[] flywheelGains = {FlywheelConstants.kP, FlywheelConstants.kF};

    // 1-7 實測
    private ShotLog shots;

    // =====================================================================
    // 2. INIT 與 START
    // =====================================================================

    @Override
    public void Init() {
        // 2-1 底盤
        swerve = new SwerveSubsystem(hardwareMap);
        swerve.setVoltageCompensation(DriveConstants.kTeleOpVoltageCompensation);

        // 2-2 機構：掛上之後每圈自動執行，找不到硬體只會警告、不會當掉
        aim = new AimTarget(swerve, alliance);
        turret = new Turret(aim, TurretConstants.kMain);
        flywheel = new Flywheel(turret);
        intake = new Intake();
        RegisterBehavior(aim);        // ! 要第一個掛，砲台和飛輪才會用到這一圈的瞄準結果
        RegisterBehavior(turret);
        RegisterBehavior(flywheel);
        RegisterBehavior(intake);

        shots = new ShotLog(swerve, aim, turret, flywheel);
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
        telemetry.addData("聯盟", alliance == Alliance.BLUE ? "藍（按 B 改紅）" : "紅（按 X 改藍）");
        telemetry.addData("起始位置", swerve.wasStartPoseFromAuto()
                ? "接續自動結束的位置" : "藍方籃框正前方、車尾靠牆，現在的車頭 = 前方");
        telemetry.addLine("LT 吸球   RT 射球   LB 吐球");
        telemetry.addLine("A 目前車頭當前方   B 鎖定車頭方向   Y 換視角");
        if (pathCorrection) telemetry.addLine("START 之後按 X = 路線修正 開 / 關");
        telemetry.addLine("十字鍵 左右 = 平移速度（按住 RB = 旋轉速度）   下 = 速度紀錄歸零");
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
        shots.recordIfAsked();
        LiveTune.apply();

        boolean testing = shots.isTesting();
        boolean ltPressed = gamepad1.left_trigger > kTriggerPressed;
        boolean rtPressed = gamepad1.right_trigger > kTriggerPressed;
        updateShooter(testing);
        updateFeeding(ltPressed, rtPressed);
        updateIntake(ltPressed, rtPressed);
        handleDriverButtons();
        handleTestButtons(testing);
        updateDrive();
        updateSpeedRecord();

        if (LiveTune.isWatched()) LiveTune.publish(liveView()); // 有開電腦網頁才送
        if (Debug.isLogCycle()) updateTelemetry();              // 10 Hz
    }

    /** 飛輪與砲台：不用按鍵，每圈自動 */
    private void updateShooter(boolean testing) {
        if (testing) {
            flywheel.spinAt(shots.getTestRpm());                // 實測中：用正在試的轉速
        } else if (flywheelMode == 2) {
            flywheel.stopWheel();                               // 即時調整選「關」
        } else if (flywheelMode == 1) {
            flywheel.spinAt(fixedRpm);                          // 即時調整選「固定轉速」
        } else if (aim.hasDistance()) {
            flywheel.spinByDistance();                          // 知道距離 → 查表決定轉速
        } else {
            flywheel.spinAt(FlywheelConstants.kNoTargetRpm);    // 不知道距離 → 固定轉速
        }
        if (turretMode == kTurretAim || testing) {
            turret.autoAim();
        } else if (turretMode == kTurretMeasure) {
            turret.runToPosition(servoPosition);                // 即時調整選「量伺服」
        } else {
            turret.turnOff();                                   // 即時調整選「停住」
        }
    }

    /** 什麼時候可以開始送球；開始之後要放開 RT 才會停 */
    private void updateFeeding(boolean ltPressed, boolean rtPressed) {
        if (!rtPressed || ltPressed) {
            feeding = false;
            shootTimer.reset();
        } else if (flywheel.isAtSpeed() && turret.isAtTarget(TurretConstants.kReadyToleranceDeg)) {
            feeding = true;
        } else if (shootTimer.seconds() > kShootMaxWaitSec) {
            feeding = true;                                     // 等太久 → 照樣送
        }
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

        // 十字鍵 ↓：速度紀錄歸零
        if (gamepad1.dpadDownWasPressed()) {
            maxSpeedMps = 0.0;
            lastLaunchSec = 0.0;
            bestLaunchSec = 0.0;
            resetMaxLoopMs();
        }

        // 十字鍵 ← / →：速度
        double speedStepPercent = 0.0;
        if (gamepad1.dpadRightWasPressed()) speedStepPercent += OIConstants.kSpeedStepPercent;
        if (gamepad1.dpadLeftWasPressed()) speedStepPercent -= OIConstants.kSpeedStepPercent;
        if (gamepad1.right_bumper) {
            drive.changeTurnSpeedPercent(speedStepPercent);
        } else {
            drive.changeDriveSpeedPercent(speedStepPercent);
        }
    }

    /** 手把 2 */
    private void handleTestButtons(boolean testing) {
        // 十字鍵：微調瞄準點
        if (gamepad2.dpadUpWasPressed()) AimTarget.nudge(kNudgeInches, 0);
        if (gamepad2.dpadDownWasPressed()) AimTarget.nudge(-kNudgeInches, 0);
        if (gamepad2.dpadLeftWasPressed()) AimTarget.nudge(0, kNudgeInches);
        if (gamepad2.dpadRightWasPressed()) AimTarget.nudge(0, -kNudgeInches);

        // Y、L3 / R3、A、B：轉速與實測
        // ! 不用 LB / RB：手把 1 的 LB 是吐球，同一支手把兼兩支時會一邊吐球一邊改轉速
        // ! 每個鍵都要每圈讀掉，不然沒在實測時按的，會留到開始實測才算
        int rpmDir = 0;
        if (gamepad2.rightStickButtonWasPressed()) rpmDir++;
        if (gamepad2.leftStickButtonWasPressed()) rpmDir--;
        boolean byDistance = gamepad2.bWasPressed() && !gamepad2.start;
        boolean record = gamepad2.aWasPressed() && !gamepad2.start;
        if (gamepad2.yWasPressed()) shots.setTesting(!testing);
        if (testing) {
            if (rpmDir != 0) shots.setTestRpm(shots.getTestRpm() + rpmDir * kTestRpmStep);
            if (record) shots.record();
        } else if (rpmDir != 0) {
            // 從現在的轉速開始加減，不會突然跳到上次的固定值
            if (flywheelMode != 1 && flywheel.getTargetRpm() > 0.0) fixedRpm = Math.rint(flywheel.getTargetRpm());
            fixedRpm = SwerveMath.clamp(fixedRpm + rpmDir * kManualRpmStep, 0.0, 6000.0);
            flywheelMode = 1;
        } else if (byDistance) {
            flywheelMode = 0;
        }

        // X：換瞄法
        if (gamepad2.xWasPressed() && !testing) {
            AimMode[] modes = AimMode.values();
            AimTarget.setAimMode(modes[(AimTarget.getAimMode().ordinal() + 1) % modes.length]);
        }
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
        shots.addTelemetry(telemetry);

        // 5-1 機構
        telemetry.addData("聯盟", alliance == Alliance.BLUE ? "藍" : "紅");
        telemetry.addData("進球", intake.getMode() + (feeding ? "（送球中）" : ""));
        if (!aim.hasDistance()) {
            telemetry.addLine("! 不知道目標距離，飛輪用固定轉速：檢查 Pinpoint");
        } else {
            telemetry.addData("瞄準點（手把 2 十字鍵移）", "kAimOffsetInches = " + AimTarget.describeOffset());
            telemetry.addData("瞄法（手把 2 X 換）", kAimNames[AimTarget.getAimMode().ordinal()]);
        }

        telemetry.addData("飛輪（手把 2 L3 / R3 調，B 依距離）", flywheelMode == 2 ? "關"
                : String.format("%s %.0f RPM，實際 %.0f", flywheelMode == 1 ? "固定" : "依距離",
                        flywheel.getTargetRpm(), flywheel.getCurrentRpm()));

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
        telemetry.addData("最高速", "%.2f m/s（十字鍵 ↓ 歸零）", maxSpeedMps);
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

    // =====================================================================
    // 6. 即時調整（電腦網頁上的滑桿與按鈕）
    // =====================================================================

    private static final String[] kAimNames = {"瞄點", "瞄線", "最長線", "正射影"};   // 順序跟 AimMode 一樣

    /** 每一行 = 網頁上的一個滑桿或一排按鈕 */
    private void registerLiveTune() {
        LiveTune.begin();
        // 6-1 瞄準
        boolean isServo = TurretConstants.kType == TurretConstants.Type.SERVO;
        LiveTune.choice(isServo ? "砲台" : "瞄準", "autoAim", "砲台", isServo ? new String[]{"停住", "自動瞄準", "量伺服"} : new String[]{"停住", "自動瞄準"},
                () -> turretMode, v -> {
                    if (v == kTurretMeasure && turretMode != kTurretMeasure && !Double.isNaN(turret.getPosition())) servoPosition = turret.getPosition();   // 從現在的位置開始，不會跳
                    turretMode = (int) v;
                });
        if (isServo) registerServoTune();
        LiveTune.choice("瞄準", "aimMode", "瞄法", kAimNames, () -> AimTarget.getAimMode().ordinal(), v -> AimTarget.setAimMode(AimMode.values()[(int) v]))
                .constant("AimConstants", "kAimMode", AimConstants.kAimMode, AimMode.values());
        aimSlider("aimIn", "往裡面", 0);   // 場地中央那一邊
        aimSlider("aimLeft", "往左", 1);     // 面對籃框的左邊

        // 6-2 飛輪
        LiveTune.choice("飛輪", "flywheelMode", "轉速", new String[]{"依距離", "固定", "關"}, () -> flywheelMode, v -> flywheelMode = (int) v);
        LiveTune.number("飛輪", "rpmOffset", "依距離時再加", "RPM", -500, 500, 25, Flywheel::getRpmOffset, Flywheel::setRpmOffset)
                .constant("FlywheelConstants", "kRpmOffset", FlywheelConstants.kRpmOffset).hint("射太短 → 加；射太遠 → 減");
        LiveTune.number("飛輪", "fixedRpm", "固定轉速", "RPM", 0, 6000, 25, () -> fixedRpm, v -> fixedRpm = v)
                .hint("轉速選「固定」才會用；找出這個距離剛好會進的轉速");

        // 6-3 進球
        LiveTune.number("進球", "shootPower", "射球時送球輪", "功率", 0.2, 1, 0.05, () -> Intake.Mode.SHOOT.feederPower,
                v -> intake.setPower(Intake.Mode.SHOOT, Intake.Mode.SHOOT.rollerPower, v))
                .constant("IntakeConstants", "kShootFeederPower", IntakeConstants.kShootFeederPower).hint("越小，每顆球隔越久");
        LiveTune.number("進球", "intakePower", "吸球滾輪", "功率", 0.2, 1, 0.05, () -> Intake.Mode.INTAKE.rollerPower,
                v -> intake.setPower(Intake.Mode.INTAKE, v, Intake.Mode.INTAKE.feederPower))
                .constant("IntakeConstants", "kIntakeRollerPower", IntakeConstants.kIntakeRollerPower);
        LiveTune.number("進球", "idlePower", "平常慢轉", "功率", 0, 1, 0.05, () -> Intake.Mode.IDLE.rollerPower,
                v -> intake.setPower(Intake.Mode.IDLE, v, Intake.Mode.IDLE.feederPower))
                .constant("IntakeConstants", "kIdleRollerPower", IntakeConstants.kIdleRollerPower).hint("球會掉出來 → 加");

        // 6-4 模式
        LiveTune.number("模式", "maxDecel", "煞車與急轉力道", "m/s²", 2, 9, 0.5, () -> drive.maxDecelMps2, v -> drive.maxDecelMps2 = v)
                .constant("OIConstants", "kTeleMaxDecelMps2", OIConstants.kTeleMaxDecelMps2).hint("會抬頭 → 減；停不下來 → 加");
        LiveTune.choice("模式", "alliance", "聯盟", new String[]{"藍方", "紅方"}, () -> alliance.ordinal(), v -> {
            alliance = Alliance.values()[(int) v];
            aim.setAlliance(alliance);
        });
        LiveTune.choice("模式", "fieldRelative", "視角", new String[]{"車頭", "場地"}, () -> fieldRelative ? 1 : 0, v -> {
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

        // 6-5 細調：平常用調參網頁自動調，這裡只給臨時微調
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

        // 6-6 車子在場地哪裡：在網頁的場地圖上拖車子
        LiveTune.action("pose", 3, v -> placeRobot(v[0], v[1], v[2]));

        // 6-7 實測
        LiveTune.choice("實測", "testing", "實測", new String[]{"關", "開"}, () -> shots.isTesting() ? 1 : 0, v -> shots.setTesting(v == 1));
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
            flywheelMode = 0;
            turretMode = kTurretAim;
        });
        LiveTune.action("shotReset", 1, v -> ShotLog.resetToConstants());
    }

    /** SERVO 型砲台：先用「伺服位置」找出三個數字，再填進下面三個滑桿 */
    private void registerServoTune() {
        LiveTune.number("砲台", "servoPosition", "伺服位置", "position", 0, 1, 0.005, () -> servoPosition, v -> servoPosition = v)
                .hint("選「量伺服」才會轉；快到底時一次按一格");
        LiveTune.number("砲台", "turretCenter", "正前方", "position", 0, 1, 0.005, () -> servoCenter, v -> turret.setServo(servoCenter = v, servoLeadSec))
                .constant("TurretConstants", "kCenterPosition", TurretConstants.kCenterPosition).hint("砲台朝車頭時的伺服位置；停著時瞄歪了也調這個");
        LiveTune.number("砲台", "turretMin", "最小", "position", 0, 1, 0.005, () -> servoMin, v -> turret.setServoEnds(servoMin = v, servoMax))
                .constant("TurretConstants", "kMinPosition", TurretConstants.kMinPosition).hint("線拉緊之前，伺服位置最小到哪裡");
        LiveTune.number("砲台", "turretMax", "最大", "position", 0, 1, 0.005, () -> servoMax, v -> turret.setServoEnds(servoMin, servoMax = v))
                .constant("TurretConstants", "kMaxPosition", TurretConstants.kMaxPosition).hint("線拉緊之前，伺服位置最大到哪裡");
        LiveTune.number("砲台", "turretLead", "提前量", "s", 0, 0.3, 0.01, () -> servoLeadSec, v -> turret.setServo(servoCenter, servoLeadSec = v))
                .constant("TurretConstants", "kServoLeadSec", TurretConstants.kServoLeadSec).hint("邊跑時砲台落後 → 加；超前 → 減");
    }

    private static void aimSlider(String key, String label, int axis) {
        LiveTune.number("瞄準", key, label, "in", -12, 12, 0.1, () -> AimTarget.getAimOffset(axis), v -> AimTarget.setAimOffset(axis, v))
                .constant("AimConstants", "kAimOffsetInches", AimConstants.kAimOffsetInches[axis]);
    }

    private void gainSlider(String key, String label, double max, double step, double[] gains, int index, String where, String constant, double saved) {
        LiveTune.number("細調", key, label, "", 0, max, step, () -> gains[index], v -> {
            gains[index] = v;
            if (gains == turretGains) {
                turret.setGains(gains[0], gains[1], gains[2], gains[3]);
                turret.setLimits(gains[4], gains[5]);
            } else flywheel.setPidf(gains[0], gains[1]);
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
        shots.markPlaced();
        drive.setDriverForward(driverForwardRad);
        drive.reset();
    }

    /** 網頁畫圖用的數字 */
    private Map<String, double[]> liveView() {
        Map<String, double[]> view = new HashMap<>();
        Pose2d pose = swerve.getPose();
        double x = DistanceUnit.METER.toInches(pose.getX()), y = DistanceUnit.METER.toInches(pose.getY());
        view.put("pose", new double[]{x, y, Math.toDegrees(pose.getHeading()), swerve.getSpeedMps(), swerve.isPoseLost() ? 1 : 0, swerve.isPoseBroken() ? 1 : 0});
        double[] wheels = new double[8];   // 每顆輪子：角度、功率
        for (int i = 0; i < 4; i++) {
            wheels[2 * i] = Math.toDegrees(swerve.getModule(i).getAngleRad());
            wheels[2 * i + 1] = swerve.getModule(i).getLastDrivePower();
        }
        view.put("wheels", wheels);
        view.put("turret", turretView(turret));
        view.put("flywheel", new double[]{flywheel.getTargetRpm(), flywheel.isConnected() ? flywheel.getCurrentRpm() : Double.NaN});
        int half = AimTarget.pickHalf(x, aim.getHalf());
        double[] offset = {AimTarget.getAimOffset(0), AimTarget.getAimOffset(1)};
        double[] left = AimTarget.goalInHalf(alliance, -1, offset), right = AimTarget.goalInHalf(alliance, 1, offset);
        double[] leftOpening = AimTarget.openingInHalf(alliance, -1), rightOpening = AimTarget.openingInHalf(alliance, 1);
        view.put("goals", new double[]{left[0], left[1], right[0], right[1], half});
        view.put("openings", new double[]{leftOpening[0], leftOpening[1], rightOpening[0], rightOpening[1]});
        view.put("fit", shots.fitHere());
        view.put("shotState", new double[]{shots.isApplied() && flywheelMode == 0 && turretMode == kTurretAim ? 1 : 0, shots.isInstalled() ? 1 : 0});
        view.put("chord", AimTarget.getAimMode() != AimMode.CHORD || !aim.hasSolution() ? new double[0]
                : Arrays.copyOfRange(AimTarget.chordPoint(half < 0 ? left : right, new double[]{x, y}), 2, 6));
        view.put("size", new double[]{DistanceUnit.METER.toInches(DriveConstants.kWheelBaseMeters), DistanceUnit.METER.toInches(DriveConstants.kTrackWidthMeters),
                DriveConstants.kPhysicalMaxSpeedMetersPerSecond, AimConstants.kLineHalfInches,
                DistanceUnit.METER.toInches(DriveConstants.kRobotLengthMeters), DistanceUnit.METER.toInches(DriveConstants.kRobotWidthMeters)});
        return view;
    }

    /** 一座砲台：{轉軸 x, y, 現在幾度, 目標幾度, 差幾度算瞄準, 卡住, 瞄準點 x, y, 球要飛多遠, 球被車速帶走多遠 x, y}（in、deg） */
    private static double[] turretView(Turret turret) {
        boolean aiming = turret.isAiming();
        double[] point = turret.getTarget().getPoint(), drift = turret.getTarget().getDrift();
        return new double[]{turret.getConfig().offsetXInches, turret.getConfig().offsetYInches, turret.getAngleDeg(),
                aiming ? turret.getTargetDeg() : Double.NaN, TurretConstants.kReadyToleranceDeg, turret.isBlocked() ? 1 : 0,
                aiming ? point[0] : Double.NaN, aiming ? point[1] : Double.NaN, aiming ? turret.getTarget().getDistanceInches() : Double.NaN,
                aiming ? drift[0] : 0.0, aiming ? drift[1] : 0.0};
    }
}
