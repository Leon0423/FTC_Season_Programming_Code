package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.PanelsView;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.core.teleop.JoystickDrive;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

/**
 * 手動：底盤 + 進球 + 飛輪 + 砲台，全部用 gamepad1；gamepad2 只有現場微調瞄準點
 *
 * <pre>
 *   按鍵              條件                      結果                              程式
 *   ────────────────────────────────────────────────────────────────────────────────
 *   X / B             只在 INIT                 選藍方 / 紅方                     InitLoop
 *   X                 按下瞬間（START 之後）    開 / 關路線修正                   3-4
 *                     只有 Swerve_PathTeleOp 有
 *   LT                按超過一半（最優先）      吸球                              3-3
 *   RT                按超過一半，LT 沒按       飛輪、砲台準備好才送球            3-2、3-3
 *   LB                按住，LT、RT 沒按         吐球                              3-3
 *   都沒按            LT、RT、LB 都沒按         滾輪慢轉，球不會掉出來            3-3
 *   不用按            每圈                      飛輪依距離調轉速、砲台自動瞄準    3-1
 *   左搖桿 / 右搖桿   推超過死區                平移 / 旋轉                       3-5
 *   A                 按下瞬間                  目前車頭 = 駕駛的前方             3-4
 *   B                 按下瞬間（START 之後）    開 / 關車頭鎖定                   3-4
 *   Y                 按下瞬間                  場地視角 / 車頭視角               3-4
 *   十字鍵 ↓          按下瞬間                  速度紀錄歸零                      3-4
 *   十字鍵 ← / →      按下瞬間                  平移速度 -/+；按住 RB 改旋轉速度  3-4
 *   手把 2 十字鍵     按下瞬間（START 之後）    瞄準點往 遠 / 近 / 左 / 右 移     3-4
 * </pre>
 *
 * 看流程：Loop() 從上往下讀就是每一圈做的事，條件都直接寫在裡面
 * * 進球、飛輪、砲台在這裡只是「下命令」，馬達由各機構自己的 Loop() 寫入（同一圈，緊接在這個 Loop() 之後）
 *
 * 檔案分區：
 *   1. 欄位
 *   2. INIT 與 START
 *   3. 每圈流程（Loop）
 *   4. 結束
 *   5. Telemetry
 */
@TeleOp(name = "Swerve_TeleOp", group = "Swerve")
public class Swerve_TeleOp extends OpObject {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 小參數（鎖死，不調）
    private static final double kTriggerPressed = 0.5;     // 板機按超過一半才算
    private static final double kShootMaxWaitSec = 0.7;    // 單位 s：RT 按住這麼久還沒準備好就直接射
    private static final double kStillMps = 0.05;          // 單位 m/s：比這慢算停著（量加速時間用）
    private static final double kLaunchMps = 1.8;          // 單位 m/s：量「從停著加速到這個速度」花多久
    private static final double kNudgeInches = 0.5;        // 單位 in：手把 2 十字鍵按一下，瞄準點移多少

    // 1-2 底盤
    private SwerveSubsystem swerve;
    private final JoystickDrive drive = new JoystickDrive();
    private boolean fieldRelative = true;      // true = 場地視角
    private double driverForwardRad = 0.0;     // 搖桿往前對應的場地方向
    protected boolean pathCorrection = false;  // true = 這個 OpMode 有路線修正（只有 Swerve_PathTeleOp）
    private boolean pathCorrectionOn = true;   // 有路線修正時，按 X 開 / 關；每次 INIT 都從「開」開始

    // 1-3 機構
    private AimTarget aim;
    private Turret turret;
    private Flywheel flywheel;
    private Intake intake;

    // * static：比賽中途重按 INIT，選過的聯盟還在（重開 App 才會回到藍方）
    private static Alliance alliance = Alliance.BLUE;

    // 1-4 射球
    private boolean feeding = false;                              // true = 這次按 RT 已經開始送球
    private final ElapsedTime shootTimer = new ElapsedTime();     // RT 按住多久

    // 1-5 速度紀錄（只給畫面看）
    private double maxSpeedMps = 0.0;
    private double lastLaunchSec = 0.0;                           // 最近一次 0 → kLaunchMps 花多久；0 = 還沒跑到
    private double bestLaunchSec = 0.0;                           // 歸零之後最快的一次
    private boolean launching = false;                            // true = 這次是從停著起步，還沒到 kLaunchMps
    private final ElapsedTime launchTimer = new ElapsedTime();    // 開始推搖桿之後多久

    // =====================================================================
    // 2. INIT 與 START
    // =====================================================================

    @Override
    public void Init() {
        // 2-1 底盤（位置 / 朝向設成自動結束的位置或 TeleOpStartConstants）
        swerve = new SwerveSubsystem(hardwareMap);
        swerve.setVoltageCompensation(DriveConstants.kTeleOpVoltageCompensation);

        // 2-2 機構：掛上之後每圈自動執行，找不到硬體只會警告、不會當掉
        aim = new AimTarget(swerve, alliance);
        turret = new Turret(aim);
        flywheel = new Flywheel(aim);
        intake = new Intake();
        RegisterBehavior(aim);        // ! 要第一個掛，砲台和飛輪才會用到這一圈的瞄準結果
        RegisterBehavior(turret);
        RegisterBehavior(flywheel);
        RegisterBehavior(intake);

        PanelsView.start();
    }

    @Override
    public void InitLoop() {
        // 2-3 X = 藍方、B = 紅方
        // ! Start + B 是 Driver Station 指定手把的組合鍵，不能當成選紅方
        if (gamepad1.x) alliance = Alliance.BLUE;
        if (gamepad1.b && !gamepad1.start) alliance = Alliance.RED;

        // 2-4 按 START 前就看得到問題：Pinpoint 沒接、輪子沒存零點、電池偏低
        // * OpObject 關掉了 autoClear，這裡要自己先 clear
        swerve.periodic();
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
                ? "接續自動結束的位置" : "預設位置，現在的車頭 = 前方");
        telemetry.addLine("LT 吸球   RT 射球   LB 吐球");
        telemetry.addLine("A 目前車頭當前方   B 鎖定車頭方向   Y 換視角");
        if (pathCorrection) telemetry.addLine("START 之後按 X = 路線修正 開 / 關");
        telemetry.addLine("十字鍵 左右 = 平移速度（按住 RB = 旋轉速度）   下 = 速度紀錄歸零");
        swerve.addTelemetry(telemetry);
    }

    @Override
    public void Start() {
        // 2-5 INIT 選好的聯盟：決定瞄準哪一側的目標
        aim.setAlliance(alliance);

        // 2-6 駕駛的前方
        if (!swerve.wasStartPoseFromAuto()) {
            driverForwardRad = swerve.getHeading();   // 沒跑自動：不知道車子在場地哪裡，用現在的車頭
        } else if (alliance == Alliance.BLUE) {
            driverForwardRad = Math.toRadians(TeleOpStartConstants.kBlueForwardHeadingDeg);
        } else {
            driverForwardRad = Math.toRadians(TeleOpStartConstants.kRedForwardHeadingDeg);
        }
        drive.setDriverForward(driverForwardRad);

        // 2-7 限制器與計時重新開始
        drive.reset();
        feeding = false;
        shootTimer.reset();
        launchTimer.reset();
        launching = true;   // 按 START 時搖桿已經推著，第一次起步也要記到
    }

    // =====================================================================
    // 3. 每圈流程（Loop）
    // =====================================================================

    @Override
    public void Loop() {
        // 3-0 先讀感測器（Pinpoint、編碼器、電壓），後面用的都是這一圈的值
        swerve.periodic();

        boolean ltPressed = gamepad1.left_trigger > kTriggerPressed;
        boolean rtPressed = gamepad1.right_trigger > kTriggerPressed;

        // ───────────── 3-1 自動執行：飛輪、砲台（不用按鍵）─────────────
        if (aim.hasDistance()) {
            flywheel.spinByDistance();                          // 知道距離 → 查表決定轉速
        } else {
            flywheel.spinAt(FlywheelConstants.kNoTargetRpm);    // 不知道距離 → 固定轉速
        }
        turret.autoAim();                                       // 沒有目標或 Pinpoint 斷線時，砲台自己會停住

        // ───────────── 3-2 RT 射球：什麼時候可以開始送球 ─────────────
        if (!rtPressed || ltPressed) {
            feeding = false;                                    // 放開 RT 或按下 LT → 下次重新檢查
            shootTimer.reset();
        } else if (flywheel.isAtSpeed() && turret.isAtTarget()) {
            feeding = true;                                     // 飛輪到速、砲台對準 → 馬上送
        } else if (shootTimer.seconds() > kShootMaxWaitSec) {
            feeding = true;                                     // 等太久 → 照樣送
        }
        // * feeding 變成 true 之後，要放開 RT 才會變回 false：每射一球飛輪都會掉速，一直重查會送一下停一下

        // ───────────── 3-3 進球：LT > RT > LB > 都沒按 ─────────────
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

        // ───────────── 3-4 設定用按鍵（都只在按下的瞬間算一次）─────────────
        // * A：目前車頭 = 駕駛的前方
        // ! Start + A 是 Driver Station 指定手把的組合鍵，不能當成重設
        if (gamepad1.aWasPressed() && !gamepad1.start) {
            Pose2d pose = swerve.getPose();
            if (swerve.isHeadingBroken()) {
                // 斷線過，朝向已經不準：駕駛把車頭擺正後按 A，朝向改回「前方」
                swerve.resetOdometry(new Pose2d(pose.getX(), pose.getY(), driverForwardRad));
            } else {
                // 平常：只換搖桿的前方，不改車子的朝向，砲台才不會瞄歪
                driverForwardRad = pose.getHeading();
                // 里程輪斷線過：按 A 代表確認過了，砲台恢復瞄準
                if (swerve.isPoseBroken()) swerve.resetOdometry(pose);
            }
            drive.setDriverForward(driverForwardRad);
            drive.reset();   // ! 座標換了，記住的速度與鎖定方向都要清掉，不然車子會往舊方向衝
        }

        // * B：車頭鎖定 開 / 關
        if (gamepad1.bWasPressed() && !gamepad1.start) {
            drive.toggleHeadingHold();
        }

        // * Y：場地視角 / 車頭視角
        if (gamepad1.yWasPressed()) {
            fieldRelative = !fieldRelative;
            drive.reset();
        }

        // * X：路線修正 開 / 關（關掉就跟 Swerve_TeleOp 一樣；再打開時從當下的位置重新開始，最多 0.6 s 後生效）
        if (pathCorrection && gamepad1.xWasPressed()) {
            pathCorrectionOn = !pathCorrectionOn;
        }

        // * 十字鍵 ↓：速度紀錄歸零
        if (gamepad1.dpadDownWasPressed()) {
            maxSpeedMps = 0.0;
            lastLaunchSec = 0.0;
            bestLaunchSec = 0.0;
            resetMaxLoopMs();
        }

        // * 十字鍵 → / ←：平移速度 ± 一格；按住 RB 時改成旋轉速度
        double speedStepPercent = 0.0;
        if (gamepad1.dpadRightWasPressed()) speedStepPercent += OIConstants.kSpeedStepPercent;
        if (gamepad1.dpadLeftWasPressed()) speedStepPercent -= OIConstants.kSpeedStepPercent;
        if (gamepad1.right_bumper) {
            drive.changeTurnSpeedPercent(speedStepPercent);
        } else {
            drive.changeDriveSpeedPercent(speedStepPercent);
        }

        // * 手把 2 十字鍵：微調現在瞄的 CELL（面對開口看，↑ 遠、↓ 近）；數字顯示在畫面上，抄回 AimConstants 才會永久保留
        if (gamepad2.dpadUpWasPressed()) aim.nudge(kNudgeInches, 0);
        if (gamepad2.dpadDownWasPressed()) aim.nudge(-kNudgeInches, 0);
        if (gamepad2.dpadLeftWasPressed()) aim.nudge(0, kNudgeInches);
        if (gamepad2.dpadRightWasPressed()) aim.nudge(0, -kNudgeInches);

        // ───────────── 3-5 底盤：搖桿 → 速度 → 四顆輪子 ─────────────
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

        // * 接續自動的位置時要繼續存：比賽中途當掉或按到 STOP，重按 INIT 位置還是對的
        if (swerve.wasStartPoseFromAuto()) swerve.savePoseForTeleOp();

        // ───────────── 3-6 速度紀錄與畫面 ─────────────
        double speedMps = swerve.getSpeedMps();
        maxSpeedMps = Math.max(maxSpeedMps, speedMps);
        // * 從推搖桿開始算，輪子轉向的時間也算進去；中途放開搖桿就不算這次
        // ! Pinpoint 斷線時車速會變成 0，不能當成停著，不然接回來會記到假的超快成績
        if (swerve.isPoseLost() || (drive.vxMps == 0.0 && drive.vyMps == 0.0)) {
            launching = !swerve.isPoseLost() && speedMps < kStillMps;   // 沒推搖桿：停著才能開始下一次
            launchTimer.reset();
        } else if (launching && speedMps >= kLaunchMps) {
            launching = false;                                  // 跑到了 → 記下時間，這次結束
            lastLaunchSec = launchTimer.seconds();
            if (bestLaunchSec == 0.0 || lastLaunchSec < bestLaunchSec) bestLaunchSec = lastLaunchSec;
        }

        if (Debug.isLogCycle()) updateTelemetry();              // 10 Hz
    }

    // =====================================================================
    // 4. 結束
    // =====================================================================

    @Override
    public void Stop() {
        // * 進球、飛輪、砲台由 OpObject 停，這裡只停底盤
        PanelsView.stop();
        if (swerve != null) {
            swerve.stopModules();
        }
    }

    // =====================================================================
    // 5. Telemetry
    // =====================================================================

    /** 只在 Debug.isLogCycle() 時呼叫：OpObject 已先 clear，SDK 會在 loop() 結束後自動 update */
    private void updateTelemetry() {
        // 5-1 機構（飛輪轉速、砲台角度由各機構自己顯示）
        telemetry.addData("聯盟", alliance == Alliance.BLUE ? "藍" : "紅");
        telemetry.addData("進球", intake.getMode() + (feeding ? "（送球中）" : ""));
        if (!aim.hasDistance()) {
            telemetry.addLine("! 不知道目標距離，飛輪用固定轉速：檢查 AimConstants 的目標座標與 Pinpoint");
        } else {
            telemetry.addData("瞄準點（手把 2 十字鍵移）", "藍方 " + AimTarget.describeGoals());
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
}
