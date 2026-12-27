package desktopsim;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve_Autonomous;
import org.firstinspires.ftc.teamcode.Swerve_PoseAuto;
import org.firstinspires.ftc.teamcode.Swerve_TeleOp;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.AimConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.teleop.JoystickDrive;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathBuilder;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower.AutoGains;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathSegment;
import org.firstinspires.ftc.teamcode.Swerve.pedro.PedroConstants;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import java.util.function.Function;
import java.util.function.LongSupplier;

/**
 * 不開畫面的檢查：把真正的 Swerve 程式放進物理模型跑一遍，印出數值並判斷通過 / 不通過
 *
 *   用法：改完 Swerve 程式後執行  .\run.ps1 check  （幾秒就跑完）
 *   有任何一項不通過 → 結束代碼 1，最後會再列一次不通過的項目
 *
 * ! 「標準」是照目前這份程式在模擬裡的表現加上餘裕訂的，用來抓「改壞了」，不是實車規格
 * ! 模型的數字（車重、摩擦、伺服）都是假設值：全部通過也還是要上實車確認
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 主程式
 *   3. 輪子（SwerveModule）
 *   4. 底盤（SwerveSubsystem）
 *   5. 定位（Pinpoint、Control Hub IMU）
 *   6. 手動（JoystickDrive）
 *   7. 自動（SegmentCommand、PathFollower）、Pedro 自動
 *   8. 條件變動
 *   9. 砲台（Turret 的兩端極限）、飛輪的距離表、寫回 Constants、Driver Hub 分頁
 *  10. 工具：判斷與印表
 *  11. 內部類別：Conditions（假設條件）、Rig（一台模擬車）
 */
public final class PhysicsCheck {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private static final int kSeeds = 10;                // 每個手動項目換幾組亂數，取最差的
    private static final double kStickSec = 0.04;        // 單位 s：手把每 40 ms 才更新一次

    private static int passed = 0;
    private static final StringBuilder failures = new StringBuilder();
    private static int failed = 0;
    private static String section = "";

    // =====================================================================
    // 2. 主程式
    // =====================================================================

    public static void main(String[] args) {
        long startNanos = System.nanoTime();
        checkModule();
        checkSubsystem();
        checkLocalization();
        checkHubImu();
        checkTeleOp();
        checkAuto();
        checkPedro();
        checkLaunch();
        checkLaunchTraps();
        checkVariations();
        checkTurret();
        checkFlywheelTable();
        if (args.length > 0) checkConstantsWriter(Path.of(args[0], "..", "java", "org", "firstinspires", "ftc", "teamcode").normalize());
        try {
            checkDriverHub();
        } catch (RuntimeException e) {   // OpMode 的執行緒還開著，不接住的話程式不會結束
            e.printStackTrace();
            count("沒跑完：" + e.getMessage(), false);
        }

        double sec = (System.nanoTime() - startNanos) / 1e9;
        print("");
        print("=====================================================================");
        print(String.format(Locale.US, "總結：%d 項通過、%d 項不通過（花了 %.1f 秒）", passed, failed, sec));
        if (failed > 0) print("不通過的項目：" + failures);
        print("=====================================================================");
        System.exit(failed > 0 ? 1 : 0);
    }

    // =====================================================================
    // 3. 輪子（SwerveModule）
    // =====================================================================

    private static void checkModule() {
        // 3-1 直接追角度：多久到、衝過頭多少、最後差多少（四顆取最差）
        section("1. 輪子 SwerveModule：從 0° 轉到目標，不翻面", "收斂 = 最後一次離目標超過 2° 的時間");
        for (double targetDeg : new double[]{0, 90, 179, -179, 180}) {
            Turn turn = turnTo(new Rig(), 0, targetDeg, false, 2);
            String name = String.format(Locale.US, "0° → %.0f°", targetDeg);
            check(name + " 收斂時間", turn.settleMs, "ms", 0, 200 + 2.6 * Math.abs(targetDeg));
            check(name + " 衝過頭", turn.overshootDeg, "°", 0, 3);
            check(name + " 停下來後的誤差", turn.residualDeg, "°", 0, 2.5);
        }

        // 3-1-1 伺服偏緊、編碼器很乾淨：最後 1° ~ 2° 要推得動，不可以停在半路被當成卡住
        for (double breakaway : new double[]{0.04, 0.06, 0.08}) {
            int stalled = 0;
            for (double noiseDeg : new double[]{0, 0.1, 0.2}) {
                for (int targetDeg = 10; targetDeg <= 170; targetDeg += 20) {
                    Conditions c = new Conditions();
                    c.servoBreakaway = breakaway;
                    Rig rig = new Rig(c, targetDeg);
                    rig.hardware.encoderNoiseDeg = noiseDeg;
                    boolean seen = false;
                    while (rig.physics.tSec < 1.6) {
                        aim(rig, Math.toRadians(targetDeg), false);
                        seen |= !rig.swerve.getStalledPods().isEmpty();
                    }
                    if (seen) stalled++;
                }
            }
            check(String.format(Locale.US, "起動功率 %.2f，27 種轉向誤判卡住", breakaway), stalled, "次", 0, 0);
        }

        // 3-1-2 編碼器接縫附近讀數亂跳：程式用的角度不可以跟著跳（四顆轉一整圈都會經過）
        Rig seam = new Rig();
        seam.hardware.encoderSeamDeg = 4;
        double worstReadDeg = 0;
        while (seam.physics.tSec < 6) {
            aim(seam, seam.physics.tSec * Math.PI, false);   // 每秒 180°
            for (int i = 0; i < 4; i++) {
                worstReadDeg = Math.max(worstReadDeg,
                        degreesApart(seam.swerve.getModule(i).getAngleRad(), seam.physics.wheelAngleRad[i]));
            }
        }
        check("經過編碼器接縫，讀到的角度最多差", worstReadDeg, "°", 0, 30);

        // 3-2 跨過 ±180°：只轉短的那一邊，不會多繞一圈
        section("   跨過 ±180°", "轉動量 = 輪子總共轉了幾度");
        check("170° → −170° 轉動量", turnTo(new Rig(), 170, -170, false, 2).travelDeg, "°", 17, 30);
        check("−170° → 170° 轉動量", turnTo(new Rig(), -170, 170, false, 2).travelDeg, "°", 17, 30);
        check("179° → −179° 轉動量", turnTo(new Rig(), 179, -179, false, 2).travelDeg, "°", 0, 8);
        check("目標連續轉 2 圈，輪子轉動量", spinTarget(new Rig()), "°", 700, 740);

        // 3-3 翻面：最多轉 90° + 遲滯 15°，而且馬達方向要跟著反
        section("   最短路徑：可以翻面", "翻面 = 輪子轉另一邊、馬達反轉；推力方向 = 馬達正反 × 輪子方向，要跟目標一樣");
        for (double targetDeg : new double[]{45, 90, 104, 106, 135, 180, -120}) {
            Turn turn = turnTo(new Rig(), 0, targetDeg, true, 2);
            String name = String.format(Locale.US, "0° → %.0f°", targetDeg);
            check(name + " 轉動量", turn.travelDeg, "°", 0, 108);
            check(name + " 推力方向偏差", turn.pushErrorDeg, "°", 0, 2.5);
        }
        check("90° 附近抖動 3 s，翻面次數", flipsNear90(), "次", 0, 1);
        double[] reverse = reverseDirection();
        check("前進 → 後退，輪子轉動量", reverse[0], "°", 0, 8);
        check("前進 → 後退，同時翻面的輪子", reverse[1], "顆", 4, 4);
    }

    /** 一次轉向的成績（四顆取最差） */
    private static final class Turn {
        double settleMs, overshootDeg, residualDeg, travelDeg, pushErrorDeg;
    }

    /** 從 fromDeg 轉到 targetDeg；離目標 settleDeg 以內才算收斂 */
    private static Turn turnTo(Rig rig, double fromDeg, double targetDeg, boolean canFlip, double settleDeg) {
        // 3-4 先停在起始角度
        // * 瞬移過去的角度，SwerveModule 最多要 0.25 s 才會相信，再加上轉回來的時間
        double target = Math.toRadians(targetDeg);
        Arrays.fill(rig.physics.wheelAngleRad, Math.toRadians(fromDeg));
        for (int k = 0; k < 80; k++) aim(rig, Math.toRadians(fromDeg), false);

        // 3-5 換目標，跑 1.2 s
        Turn result = new Turn();
        double start = rig.physics.tSec;
        double[] first = rig.physics.wheelAngleRad.clone(), last = first.clone();
        double[] travel = new double[4];
        while (rig.physics.tSec < start + 1.2) {
            aim(rig, target, canFlip);
            for (int i = 0; i < 4; i++) {
                double angle = rig.physics.wheelAngleRad[i];
                double error = SwerveMath.angleWrapRad(target - angle);
                if (canFlip && Math.abs(error) > Math.PI / 2) error = SwerveMath.angleWrapRad(error + Math.PI);
                if (Math.abs(Math.toDegrees(error)) > settleDeg) {
                    result.settleMs = Math.max(result.settleMs, (rig.physics.tSec - start) * 1000);
                }
                // 衝過頭 = 沿著轉動的方向超過目標（0° → 180° 往哪邊轉都對，所以看實際轉的方向）
                if (!canFlip && Math.abs(error) < Math.PI / 2) {
                    result.overshootDeg = Math.max(result.overshootDeg, -Math.toDegrees(error) * Math.signum(angle - first[i]));
                }
                travel[i] += Math.abs(Math.toDegrees(angle - last[i]));
                last[i] = angle;
            }
        }

        // 3-6 最後的誤差與推力方向
        for (int i = 0; i < 4; i++) {
            double angle = rig.physics.wheelAngleRad[i];
            double pushAngle = rig.hardware.getDrivePower(i) < 0 ? angle + Math.PI : angle;
            result.travelDeg = Math.max(result.travelDeg, travel[i]);
            result.residualDeg = Math.max(result.residualDeg, degreesApart(angle, target));
            result.pushErrorDeg = Math.max(result.pushErrorDeg, degreesApart(pushAngle, target));
        }
        return result;
    }

    /** 四顆輪子都轉向 target；canFlip = 用平常開車的方式（可以翻面，並給一點點驅動） */
    private static void aim(Rig rig, double target, boolean canFlip) {
        rig.swerve.periodic();
        for (int i = 0; i < 4; i++) {
            if (canFlip) rig.swerve.getModule(i).setDesiredPower(target, 0.05, false);
            else rig.swerve.getModule(i).runTurnOnly(target);
        }
        rig.advance();
    }

    private static double spinTarget(Rig rig) {
        double start = rig.physics.tSec, startAngle = rig.physics.wheelAngleRad[0];
        double sec = 4.0;   // 每秒 180°
        while (rig.physics.tSec < start + sec + 0.5) {
            aim(rig, Math.min(rig.physics.tSec - start, sec) * Math.PI, false);
        }
        return Math.toDegrees(rig.physics.wheelAngleRad[0] - startAngle);
    }

    /** 搖桿在 90° 附近晃（標準差 6°）：數程式選的方向翻了幾次（四顆取最多） */
    private static double flipsNear90() {
        Rig rig = new Rig();
        Random random = new Random(5);
        int[] flips = new int[4];
        double[] last = new double[4];
        double target = 0;
        for (int k = 0; k < 250; k++) {
            if (k % 4 == 0) target = Math.toRadians(90 + random.nextGaussian() * 6);
            aim(rig, target, true);
            for (int i = 0; i < 4; i++) {
                double chosen = rig.targetRad(i);
                if (k > 0 && degreesApart(chosen, last[i]) > 120) flips[i]++;
                last[i] = chosen;
            }
        }
        return Arrays.stream(flips).max().orElse(0);
    }

    /** 前進中改成後退 → {輪子最多轉了幾度, 馬達反轉的有幾顆} */
    private static double[] reverseDirection() {
        Rig rig = new Rig();
        rig.tele(1.0, 1, 0, 0);
        double[] before = rig.physics.wheelAngleRad.clone();
        double most = 0;
        double end = rig.physics.tSec + 0.6;
        while (rig.physics.tSec < end) {
            rig.tele(0.01, -1, 0, 0);
            for (int i = 0; i < 4; i++) most = Math.max(most, Math.toDegrees(Math.abs(rig.physics.wheelAngleRad[i] - before[i])));
        }
        int reversed = 0;
        for (int i = 0; i < 4; i++) if (rig.hardware.getDrivePower(i) < 0) reversed++;
        return new double[]{most, reversed};
    }

    // =====================================================================
    // 4. 底盤（SwerveSubsystem）
    // =====================================================================

    private static void checkSubsystem() {
        // 4-1 跟自己算的理論值比：每顆輪子的速度 = 車速 + 旋轉 × 輪子位置
        section("2. 底盤 SwerveSubsystem：四顆輪子的角度與功率，跟理論值比", "超過最高速度時，四顆要一起等比例縮小");
        checkKinematics("純前進 1 m/s", 1, 0, 0);
        checkKinematics("純左移 1 m/s", 0, 1, 0);
        checkKinematics("純旋轉 5 rad/s", 0, 0, 5);
        checkKinematics("前進 0.8 + 左移 0.4 + 旋轉 3", 0.8, 0.4, 3);
        checkKinematics("全速前進 + 旋轉 6（會超速）", 2.0, 0, 6);

        // 4-2 功率上限、停車
        section("   功率上限與停車", "");
        Rig rig = new Rig();
        Random random = new Random(3);
        double most = 0;
        for (int k = 0; k < 400; k++) {
            rig.swerve.periodic();
            rig.swerve.drive(random.nextGaussian() * 3, random.nextGaussian() * 3, random.nextGaussian() * 15, k % 2 == 0, Rig.kLoopSec);
            for (int i = 0; i < 4; i++) {
                most = Math.max(most, Math.max(Math.abs(rig.hardware.getDrivePower(i)), Math.abs(rig.hardware.getTurnPower(i))));
            }
            rig.advance();
        }
        check("亂給 400 種命令，最大功率", most, "", 0, 1);
        rig.swerve.drive(0, 0, 0, true, Rig.kLoopSec);
        check("命令 0 時，四輪驅動 + 轉向功率總和", rig.totalPower(), "", 0, 0);
        rig.tele(0.5, 1, 1, 1);
        rig.swerve.stopModules();
        check("stopModules() 後，四輪功率總和", rig.totalPower(), "", 0, 0);

        // 4-3 場地視角：車頭朝哪裡都要往場地 +x 走
        section("   場地視角：命令往場地 +x，車子真正走的方向", "");
        for (double headingDeg : new double[]{0, 90, -135}) {
            check(String.format(Locale.US, "車頭 %.0f°，不旋轉，方向偏差", headingDeg), fieldDirectionErrorDeg(headingDeg, 0), "°", 0, 2);
        }
        check("一邊走一邊轉 3 rad/s，方向偏差", fieldDirectionErrorDeg(0, 3), "°", 0, 4);
    }

    private static void checkKinematics(String name, double vx, double vy, double omega) {
        Rig rig = new Rig();
        double end = rig.physics.tSec + 0.8;
        while (rig.physics.tSec < end) {
            rig.swerve.periodic();
            rig.swerve.drive(vx, vy, omega, false, Rig.kLoopSec);
            rig.advance();
        }
        // 理論值：輪子在車子中心的 (±前後輪距/2, ±左右輪距/2)
        double[] x = new double[4], y = new double[4];
        double fastest = 0;
        for (int i = 0; i < 4; i++) {
            x[i] = vx - omega * (i % 2 == 0 ? 1 : -1) * DriveConstants.kTrackWidthMeters / 2;
            y[i] = vy + omega * (i < 2 ? 1 : -1) * DriveConstants.kWheelBaseMeters / 2;
            fastest = Math.max(fastest, Math.hypot(x[i], y[i]));
        }
        double shrink = Math.min(1.0, DriveConstants.kMaxAchievableSpeedMps / fastest);
        double worstDeg = 0, worstPower = 0;
        for (int i = 0; i < 4; i++) {
            double power = rig.hardware.getDrivePower(i);
            double angle = rig.physics.wheelAngleRad[i] + (power < 0 ? Math.PI : 0);
            double expected = DriveConstants.kDriveKsPower + DriveConstants.kDriveKvPowerPerMps * Math.hypot(x[i], y[i]) * shrink;
            worstDeg = Math.max(worstDeg, degreesApart(angle, Math.atan2(y[i], x[i])));
            worstPower = Math.max(worstPower, Math.abs(Math.abs(power) - expected));
        }
        check(name + "：角度最大差", worstDeg, "°", 0, 2.5);
        check(name + "：功率最大差", worstPower, "", 0, 0.03);
    }

    private static double fieldDirectionErrorDeg(double headingDeg, double omega) {
        Rig rig = new Rig();
        rig.place(0, 0, headingDeg);
        double startX = 0, startY = 0, start = rig.physics.tSec;
        while (rig.physics.tSec < start + 2.0) {
            if (rig.physics.tSec < start + 0.6) {   // 起步那 0.6 s 輪子還在轉，不算
                startX = rig.physics.x;
                startY = rig.physics.y;
            }
            rig.swerve.periodic();
            rig.swerve.drive(1.0, 0, omega, true, Rig.kLoopSec);
            rig.advance();
        }
        return Math.toDegrees(Math.abs(Math.atan2(rig.physics.y - startY, rig.physics.x - startX)));
    }

    // =====================================================================
    // 5. 定位（Pinpoint、Control Hub IMU）
    // =====================================================================

    private static void checkLocalization() {
        section("3. 定位 Pinpoint", "讀取失敗時 driver 會回傳全部 0，程式要沿用上一圈的位置");

        // 5-1 每 20 圈壞讀一次：位置與朝向不能跳
        Rig rig = new Rig();
        rig.place(1, 2, 60);
        rig.tele(1.0, 1, 0, 0);
        double jump = 0, headingJump = 0;
        Pose2d last = rig.swerve.getPose();
        for (int k = 0; k < 80; k++) {
            rig.hardware.pinpointDead = k % 20 == 10;
            rig.tele(0.001, 1, 0, 0);   // 剛好一圈
            Pose2d now = rig.swerve.getPose();
            jump = Math.max(jump, 100 * Math.hypot(now.getX() - last.getX(), now.getY() - last.getY()));
            headingJump = Math.max(headingJump, degreesApart(now.getHeading(), last.getHeading()));
            last = now;
        }
        check("單圈壞讀，位置一圈最多跳", jump, "cm", 0, 6);
        check("單圈壞讀，朝向一圈最多跳", headingJump, "°", 0, 2);
        check("單圈壞讀，誤判成斷線", rig.swerve.isPoseLost() ? 1 : 0, "次", 0, 0);

        // 5-2 斷線 0.5 s：0.2 s 後要回報，接回來位置要正確
        rig.hardware.pinpointDead = true;
        double cut = rig.physics.tSec, reported = -1, slowest = 9;
        while (rig.physics.tSec < cut + 0.5) {
            rig.tele(0.001, 1, 0, 0);
            if (reported < 0 && rig.swerve.isPoseLost()) reported = rig.physics.tSec - cut;
            slowest = Math.min(slowest, rig.speed());
        }
        check("斷線多久後回報「位置不可信」", reported, "s", 0.15, 0.25);
        check("斷線期間手動還能開，最慢車速", slowest, "m/s", 1.2, 3);
        rig.hardware.pinpointDead = false;
        rig.tele(0.05, 1, 0, 0);
        check("接回來後的位置誤差", rig.poseErrorCm(), "cm", 0, 4);
        check("接回來後還在回報斷線", rig.swerve.isPoseLost() ? 1 : 0, "次", 0, 0);

        // 5-2-1 里程輪線掉了之後又讀壞一圈：警告不能消失
        rig = new Rig();
        rig.hardware.podsUnplugged = true;
        rig.tele(0.5, 0, 0, 0);
        double cleared = 0;
        for (int k = 0; k < 40; k++) {
            rig.hardware.pinpointDead = k == 5;
            rig.tele(0.001, 0, 0, 0);
            if (!rig.swerve.isPoseLost()) cleared++;
        }
        check("里程輪線掉了又讀壞一圈，警告消失幾圈", cleared, "圈", 0, 0);

        // 5-2-2 Pinpoint 斷電又接回來：位置從 0 重新算，不可以拿錯的位置給 TeleOp
        rig = new Rig();
        rig.place(1, 2, 90);
        rig.swerve.periodic();
        rig.swerve.savePoseForTeleOp();
        rig.hardware.pinpointDead = true;
        rig.tele(0.6, 0, 0, 0);
        rig.hardware.pinpointDead = false;
        rig.hardware.pinpointRebooted = true;
        rig.tele(0.3, 0, 0, 0);
        rig.swerve.savePoseForTeleOp();
        check("斷電重開後，換回斷線前的朝向，誤差", degreesApart(rig.swerve.getHeading(), Math.PI / 2), "°", 0, 2);
        check("斷電重開後，仍提醒要按 A", rig.swerve.isPoseBroken() ? 1 : 0, "", 1, 1);
        SwerveSubsystem teleOp = new SwerveSubsystem(new SimHardware(new RobotPhysics(), 0));
        check("斷電重開後，TeleOp 接到的朝向誤差", degreesApart(teleOp.getHeading(), Math.PI / 2), "°", 0, 1);
        teleOp = new SwerveSubsystem(new SimHardware(new RobotPhysics(), 0));
        check("TeleOp 重按一次 INIT，朝向誤差", degreesApart(teleOp.getHeading(), Math.PI / 2), "°", 0, 1);
        rig.pressA = true;
        rig.tele(0.1, 0, 0, 0);
        check("斷電重開後按 A，位置恢復可信", rig.swerve.isPoseBroken() ? 0 : 1, "", 1, 1);

        // 5-2-1 平常按 A：只換搖桿的前方，朝向不能變，砲台才不會瞄歪
        rig = new Rig();
        rig.place(0, 0, 90);
        rig.pressA = true;
        rig.tele(0.6, 1, 0, 0);
        check("車頭 90° 按 A，朝向改變", degreesApart(rig.swerve.getHeading(), rig.physics.headingRad), "°", 0, 2);
        check("車頭 90° 按 A 後往前推，方向偏差", degreesApart(Math.atan2(rig.physics.vy, rig.physics.vx), Math.PI / 2), "°", 0, 5);

        // 5-3 開到一半重設位置與朝向：之後要從新的位置接續
        rig = new Rig();
        rig.tele(0.8, 1, 0.5, 0.4);
        rig.tele(0.8, 0, 0, 0);
        double x0 = rig.physics.x, y0 = rig.physics.y, h0 = rig.physics.headingRad;
        rig.swerve.periodic();
        rig.swerve.resetOdometry(pose(1.0, 2.0, 90));
        check("resetOdometry 後的位置誤差", 100 * Math.hypot(rig.swerve.getPose().getX() - 1, rig.swerve.getPose().getY() - 2), "cm", 0, 0.01);
        check("resetOdometry 後的朝向誤差", degreesApart(rig.swerve.getHeading(), Math.PI / 2), "°", 0, 0.01);
        rig.drive.reset();
        rig.tele(1.0, 1, 0, 0.3);
        rig.tele(0.6, 0, 0, 0);
        // 真正走的位移轉到新座標，要跟程式讀到的一樣
        double turn = Math.PI / 2 - h0;
        double dx = rig.physics.x - x0, dy = rig.physics.y - y0;
        double expectedX = 1 + dx * Math.cos(turn) - dy * Math.sin(turn), expectedY = 2 + dx * Math.sin(turn) + dy * Math.cos(turn);
        check("重設後再開 1 s，位置誤差",
                100 * Math.hypot(rig.swerve.getPose().getX() - expectedX, rig.swerve.getPose().getY() - expectedY), "cm", 0, 1);
        check("重設後再開 1 s，朝向誤差", degreesApart(rig.swerve.getHeading(), rig.physics.headingRad + turn), "°", 0, 1);
    }

    /** 5-4 朝向改用 Control Hub IMU（GyroConstants 3-1-1）；跑完把開關改回原本的值 */
    private static void checkHubImu() {
        section("   朝向改用 Control Hub IMU", "Pinpoint 斷線時朝向不能歪；Hub IMU 斷線時要自動改回 Pinpoint");
        boolean original = GyroConstants.kUseControlHubImu;
        GyroConstants.kUseControlHubImu = true;
        try {
            // 5-4-1 邊走邊轉，每 20 圈 Hub IMU 壞讀一次
            Rig rig = new Rig();
            rig.place(0, 0, 60);
            double worst = 0;
            for (int k = 0; k < 80; k++) {
                rig.hardware.hubImuDead = k % 20 == 10;
                rig.tele(0.001, 0.5, 0, 0.3);
                if (!rig.hardware.hubImuDead) worst = Math.max(worst, headingErrorDeg(rig));
            }
            check("邊走邊轉、偶爾壞讀，朝向最大誤差", worst, "°", 0, 8);
            rig.tele(1.0, 0, 0, 0);
            check("停下來後，朝向誤差", headingErrorDeg(rig), "°", 0, 0.5);

            // 5-4-2 轉彎途中 Pinpoint 斷電又接回來：朝向不能歪，也不用請駕駛擺正車頭
            rig.hardware.pinpointDead = true;
            double before = rig.physics.headingRad;
            rig.tele(0.6, 0, 0, 0.5);
            check("Pinpoint 斷線期間車子轉了", degreesApart(rig.physics.headingRad, before), "°", 20, 180);
            check("Pinpoint 斷線期間仍讀得到朝向", rig.swerve.isHeadingReadable() ? 1 : 0, "", 1, 1);
            check("Pinpoint 斷線期間回報位置不可信", rig.swerve.isPoseLost() ? 1 : 0, "", 1, 1);
            rig.hardware.pinpointDead = false;
            rig.hardware.pinpointRebooted = true;
            rig.tele(1.0, 0, 0, 0);
            check("Pinpoint 重開後，朝向誤差", headingErrorDeg(rig), "°", 0, 0.5);
            check("Pinpoint 重開後，誤報車頭歪了", rig.swerve.isHeadingBroken() ? 1 : 0, "次", 0, 0);
            check("Pinpoint 重開後，仍提醒位置不可信", rig.swerve.isPoseBroken() ? 1 : 0, "", 1, 1);

            // 5-4-3 換 Hub IMU 斷線：改用 Pinpoint（上面重開時朝向已經寫回 Pinpoint，要接得上）
            rig.hardware.hubImuDead = true;
            rig.tele(0.6, 0, 0, 0.5);
            rig.tele(1.0, 0, 0, 0);
            check("Hub IMU 斷線後改用 Pinpoint，朝向誤差", headingErrorDeg(rig), "°", 0, 0.5);

            // 5-4-4 INIT 時就讀不到 Hub IMU
            RobotPhysics physics = new RobotPhysics();
            SimHardware hardware = new SimHardware(physics, 0);
            hardware.hubImuDead = true;
            SwerveSubsystem swerve = new SwerveSubsystem(hardware);
            SwerveDesktopSim.placeRobot(physics, hardware, swerve, pose(0, 0, 45));
            swerve.periodic();
            check("INIT 就讀不到 Hub IMU，朝向誤差", degreesApart(swerve.getHeading(), physics.headingRad), "°", 0, 0.5);

            // 5-4-5 Pedro：假 Pinpoint 沒有模擬 setPosition()，朝向只會停在 0 開始算；讀到 90 + 轉的角度就代表用的是 Hub IMU
            physics = new RobotPhysics();
            hardware = new SimHardware(physics, 0);
            PedroConstants.SafePinpoint localizer = PedroConstants.createLocalizer(hardware);
            localizer.setPose(new com.pedropathing.math.Pose(10, 20, Math.PI / 2));
            physics.place(0, 0, Math.toRadians(50));
            hardware.resync();
            localizer.update();
            check("Pedro 設 90° 再轉 50°，朝向誤差", degreesApart(localizer.state().pose().heading(), Math.toRadians(140)), "°", 0, 0.5);
        } finally {
            GyroConstants.kUseControlHubImu = original;
        }
    }

    private static double headingErrorDeg(Rig rig) {
        return degreesApart(rig.swerve.getHeading(), rig.physics.headingRad);
    }

    // =====================================================================
    // 6. 手動（JoystickDrive）
    // =====================================================================

    private static void checkTeleOp() {
        section("4. 手動 JoystickDrive", "每項換 " + kSeeds + " 組亂數取最差；-1 代表一直沒達到");
        double[][] r = runs(PhysicsCheck::startUp);
        checkWorst("起步到 1 m/s", r, 0, "s", 0, 0.35);
        checkWorst("起步打滑", r, 1, "cm", 0, 4);

        r = runs(PhysicsCheck::forwardToLeft);
        checkWorst("全速前進 → 左，走到新方向", r, 0, "s", 0, 0.75);
        // * 伺服自己轉 90° 約 0.28 s；比這慢很多 = 控制程式讓輪子等，不是伺服或 PID 慢
        checkWorst("全速前進 → 左，四輪對準新方向", r, 3, "s", 0, 0.38);
        checkWorst("全速前進 → 左，舊方向多滑", r, 1, "m", 0, 0.5);
        checkWorst("全速前進 → 左，車頭被甩偏", r, 2, "°", 0, 6);

        // * 兩項要一起看：輪子沒轉到位就出力，起步快一點但會先往前跑（完全不降時 0.30 s、偏 13 cm）
        r = runs(PhysicsCheck::startSideways);
        checkWorst("停著（輪子朝前）→ 左，到 1 m/s", r, 0, "s", 0, 0.45);
        checkWorst("停著（輪子朝前）→ 左，往前偏", r, 1, "cm", 0, 7);

        // * 連續換方向時四輪到位時間不同，車頭會被帶著擺
        r = runs(PhysicsCheck::weave);
        checkWorst("全速、每 0.35 s 左右換 30°，車頭最多擺", r, 0, "°", 0, 9);

        // * 直走看起來比旋轉慢，是因為輪子離中心只有 17 cm：輪子轉速其實一樣，馬達也都全開
        r = runs(PhysicsCheck::straightVersusSpin);
        checkWorst("直走 ÷ 原地轉，輪子轉速比", r, 0, "倍", 0.95, 1.05);
        checkWorst("全速直走，驅動功率", r, 1, "", 0.99, 1);

        // * 120° 剛過翻面門檻：高速時翻面要先煞停再反轉，會慢到 0.77 s
        r = runs(PhysicsCheck::forwardToBackLeft);
        checkWorst("全速前進 → 左後 120°，到 1.5 m/s", r, 0, "s", 0, 0.70);

        // * 剛好在翻面門檻上：四顆沒有一起決定的話，車頭會被甩 10° ~ 20°
        r = runs(rig -> flipEdge(rig, 0, 105, 0));
        checkWorst("停著 → 105°（翻面門檻），車頭被甩偏", r, 0, "°", 0, 6);
        r = runs(rig -> flipEdge(rig, 1, 150, 0));
        checkWorst("全速 → 150°（翻面門檻），車頭被甩偏", r, 0, "°", 0, 6);
        r = runs(rig -> flipEdge(rig, 1, 150, 2));
        checkWorst("鎖車頭、歪 2°，全速 → 150°，車頭被甩偏", r, 0, "°", 0, 6);
        r = runs(PhysicsCheck::holdThenRelease);
        checkWorst("鎖車頭、歪 3°，全速 → 放開，離鎖定方向", r, 0, "°", 0, 6);
        r = runs(PhysicsCheck::spinThenPush);
        // * 正常約 24°；自轉中也「滾得快就少翻面」的話會變 61°
        checkWorst("自轉放開 0.1 s 就往前全推，車頭再轉", r, 0, "°", 0, 40);

        r = runs(PhysicsCheck::forwardToBack);
        checkWorst("全速前進 → 後退，反向到 1.6 m/s", r, 0, "s", 0, 1.2);
        checkWorst("全速前進 → 後退，多衝出去", r, 1, "m", 0, 0.60);
        checkWorst("全速前進 → 後退，最低電壓", r, 2, "V", 8.0, 13);

        r = runs(PhysicsCheck::halfStick);
        checkWorst("全速 → 收半油，降到 1.2 m/s", r, 0, "s", 0, 0.35);
        checkWorst("全速 → 收半油，0.5 s 後車速", r, 1, "m/s", 0.6, 1.2);

        r = runs(PhysicsCheck::releaseStick);
        checkWorst("全速 → 放開，停下來", r, 0, "s", 0, 0.85);
        checkWorst("全速 → 放開，滑行", r, 1, "m", 0, 0.60);
        checkWorst("全速 → 放開，往旁邊偏", r, 2, "cm", 0, 2);
        checkWorst("全速 → 放開，車頭被甩偏", r, 3, "°", 0, 3);
        checkWorst("全速 → 放開，煞車途中最大驅動功率（0 = 只用 BRAKE，不逆轉馬達）", r, 4, "", 0, 0);

        r = runs(PhysicsCheck::releaseTurn);
        checkWorst("全速旋轉 → 放開（鎖車頭），停轉", r, 0, "s", 0, 0.80);
        checkWorst("全速旋轉 → 放開，停好後又彈回", r, 1, "°", 0, 4);

        r = runs(PhysicsCheck::reverseTurn);
        checkWorst("旋轉反打，反向到 6 rad/s", r, 0, "s", 0, 1.0);
        checkWorst("旋轉反打，最低電壓", r, 1, "V", 8.0, 13);

        r = runs(PhysicsCheck::driveWhileTurning);
        checkWorst("直推 + 旋轉 2 s，路線偏向", r, 0, "°", 0, 5);
        checkWorst("直推 + 旋轉 2 s，旋轉速度", r, 1, "rad/s", 3, 12);

        // * 旋轉全推時車子轉得比搖桿要求的慢很多：朝向補償要用實測角速度，用要求值會偏到 9° 以上
        r = runs(PhysicsCheck::driveWhileTurningSlowLoop);
        checkWorst("直推 + 旋轉全推，一圈 20 ms，路線偏向", r, 0, "°", 0, 8);
        // * 兩桿一起推時，車子不能只顧著轉而走不動
        for (double turn : new double[]{0.4, 0.8, 1.0}) {
            Rig both = new Rig();
            both.tele(0.6, 1, 0, turn);
            double x0 = both.physics.x, y0 = both.physics.y, h0 = both.physics.headingRad;
            both.tele(1.5, 1, 0, turn);
            check(String.format("平移全推 + 旋轉 %.1f，平均車速", turn),
                    Math.hypot(both.physics.x - x0, both.physics.y - y0) / 1.5, "m/s", 1.1, 2.1);
            check(String.format("平移全推 + 旋轉 %.1f，旋轉速度", turn), (both.physics.headingRad - h0) / 1.5, "rad/s", 2, 12);
        }

        // * 朝向停在舊值，鎖車頭會一直修、車子自轉不停（沒處理時 5 s 轉 175°）
        r = runs(PhysicsCheck::holdWhenPinpointDies);
        checkWorst("鎖車頭、歪 25° 時斷線，放開 5 s 自轉", r, 0, "°", 0, 15);

        r = runs(PhysicsCheck::stickCircle);
        checkWorst("搖桿畫圓（每秒半圈），方向落後", r, 0, "°", 0, 30);
        checkWorst("搖桿畫圓，平均車速", r, 1, "m/s", 1.2, 2.1);

        // * 零點歪幾度就偏幾度；偏得比歪的還多 = 參考速度被實際速度帶走，越開越偏
        r = runs(rig -> offsetsCrooked(rig, 5));
        checkWorst("四顆零點都歪 5°，全速直推偏向", r, 0, "°", 0, 8);
        r = runs(rig -> offsetsCrooked(rig, 15));
        checkWorst("四顆零點都歪 15°，全速直推偏向", r, 0, "°", 0, 18);

        r = runs(PhysicsCheck::podsReversed);
        checkWorst("Pinpoint 兩個方向都填反，手動極速", r, 0, "m/s", 1.8, 2.2);

        r = runs(PhysicsCheck::podsUnplugged);
        checkWorst("里程輪線掉了，手動極速", r, 0, "m/s", 1.8, 2.2);

        // * 速度沒有跟著轉到新座標時，會變成高速直接逆轉馬達（55 A、7.3 V）
        r = runs(PhysicsCheck::resetViewWhileDriving);
        checkWorst("行駛中重設視角（差 180°），最低電壓", r, 0, "V", 8.0, 13);
        checkWorst("行駛中重設視角（差 180°），打滑", r, 1, "cm", 0, 4);

        r = runs(PhysicsCheck::badReadAfterTurn);
        checkWorst("全速旋轉放開後壞讀一圈，車頭彈回", r, 0, "°", 0, 4);

        r = runs(PhysicsCheck::shovedWhileHolding);
        checkWorst("停著鎖車頭，被 60 N 推 1.5 s，推走", r, 0, "m", 0, 0.6);

        r = runs(PhysicsCheck::pushedBack);
        checkWorst("被對手用 80 N 往回推，1.5 s 平均功率", r, 0, "", 0.6, 1);
        checkWorst("被對手用 80 N 往回推，1.5 s 後車速", r, 1, "m/s", 0.2, 2.1);

        r = runs(PhysicsCheck::jammedPod);
        checkWorst("左前輪轉向卡死，車頭被帶偏", r, 0, "°", 0, 80);
        checkWorst("左前輪轉向卡死，2 s 後往左車速", r, 1, "m/s", 0.8, 2.1);
        checkWorst("左前輪轉向卡死，有回報卡住", r, 2, "", 1, 1);

        // * 別的機構把迴圈拖到 100 ms 以上時，卡住保護也要有效
        r = runs(PhysicsCheck::jammedPodSlowLoop);
        checkWorst("轉向卡死、一圈 115 ms，有回報卡住", r, 0, "", 1, 1);
        checkWorst("轉向卡死、一圈 115 ms，出力時間比例", r, 1, "", 0, 0.75);

        r = runs(PhysicsCheck::pushWall);
        checkWorst("頂牆 1 s，平均推力", r, 0, "N", 40, 130);
        checkWorst("頂牆後放開反向，1 s 後離牆", r, 1, "m", 0.6, 3);

        // * 路線修正（Swerve_PathTeleOp）：沒開 → 有開，看偏多少；零點歪 5° 沒開約 30 cm、有開約 5 cm
        section("   手動 + 路線修正 correctPath", "全速直推 2 s（約 3.4 m）後往旁邊偏多少");
        r = runs(rig -> pathDrift(rig, false, 5, 0));
        checkWorst("四顆零點歪 5°，沒開（對照）", r, 0, "cm", 20, 40);
        r = runs(rig -> pathDrift(rig, true, 5, 0));
        checkWorst("四顆零點歪 5°，有開", r, 0, "cm", 0, 8);
        r = runs(rig -> pathDrift(rig, true, 15, 0));
        checkWorst("四顆零點歪 15°，有開", r, 0, "cm", 0, 20);
        r = runs(rig -> pathDrift(rig, true, 0, 0.5));
        checkWorst("邊走邊轉，有開", r, 0, "cm", 0, 4);
        // * 開到一半才按 X 打開：從當下的位置開始，不可以倒回去補關著時偏掉的（那樣會是負的十幾 cm）
        // * 一開始最多等 0.6 s 側滑停下來才修，這段還會偏十幾 cm；之後就要穩住（一直不修的話每秒約偏 20 cm）
        r = runs(rig -> {
            pathDrift(rig, false, 5, 0);
            double before = rig.physics.y;
            rig.pathCorrection = true;
            rig.tele(1, 1, 0, 0);
            double settled = rig.physics.y;
            rig.tele(1, 1, 0, 0);
            return new double[]{100 * (settled - before) * Math.signum(before), 100 * Math.abs(rig.physics.y - settled)};
        });
        checkWorst("開到一半才打開，第 1 s 又偏多少", r, 0, "cm", -2, 20);
        checkWorst("開到一半才打開，第 2 s 又偏多少", r, 1, "cm", 0, 5);
        // * 不能為了修正讓換方向變慢，也不能把慣性側滑當成飄、倒回去補
        r = runs(rig -> {
            rig.pathCorrection = true;
            return forwardToLeft(rig);
        });
        checkWorst("有開，全速前進 → 左，走到新方向", r, 0, "s", 0, 0.75);
        checkWorst("有開，全速前進 → 左，舊方向多滑", r, 1, "m", 0, 0.5);
        checkWorst("有開，全速前進 → 左，車頭被甩偏", r, 2, "°", 0, 6);
        // ! 里程輪方向填反時修正會越修越偏：要自己放棄，不可以整路轉 20° 開走（那樣會偏 1.2 m）
        r = runs(rig -> {
            rig.hardware.yPodReversed = true;
            return pathDrift(rig, true, 5, 0);
        });
        checkWorst("有開，左右里程輪填反 + 零點歪 5°", r, 0, "cm", 0, 90);
    }

    /** 全速直推 2 s → {往旁邊偏多少 (cm)} */
    private static double[] pathDrift(Rig rig, boolean pathCorrection, double offsetErrorDeg, double turn) {
        rig.pathCorrection = pathCorrection;
        Arrays.fill(rig.hardware.offsetErrorDeg, offsetErrorDeg);
        rig.tele(2, 1, 0, turn);
        return new double[]{100 * Math.abs(rig.physics.y)};
    }

    private interface Case {
        double[] run(Rig rig);
    }

    /** 換幾組亂數各跑一次 → [第幾組][第幾個數字] */
    private static double[][] runs(Case scenario) {
        double[][] runs = new double[kSeeds][];
        for (int seed = 0; seed < kSeeds; seed++) runs[seed] = scenario.run(new Rig(new Conditions(), seed));
        return runs;
    }

    /** 每組的第 column 個數字，挑離標準最近（或超出最多）的那一組來判斷 */
    private static void checkWorst(String name, double[][] runs, int column, String unit, double min, double max) {
        double worst = 0, worstRoom = Double.POSITIVE_INFINITY;
        for (double[] run : runs) {
            double value = run[column];
            double room = min == 0 && value >= 0 ? max - value : Math.min(value - min, max - value);
            if (room >= worstRoom) continue;
            worstRoom = room;
            worst = value;
        }
        check(name, worst, unit, min, max);
    }

    private static double[] startUp(Rig rig) {
        double start = rig.physics.tSec, reach = -1;
        while (rig.physics.tSec < start + 1) {
            rig.tele(0.001, 1, 0, 0);
            if (reach < 0 && rig.physics.vx > 1) reach = rig.physics.tSec - start;
        }
        return new double[]{reach, rig.physics.slipMeters * 100};
    }

    private static double[] forwardToLeft(Rig rig) {
        rig.tele(1.6, 1, 0, 0);
        double start = rig.physics.tSec, startX = rig.physics.x, startHeading = rig.physics.headingRad, reach = -1, bent = 0, aimed = 0;
        while (rig.physics.tSec < start + 1.5) {
            rig.tele(0.001, 0, 1, 0);
            for (int i = 0; i < 4; i++) {   // 離「左」還超過 8° 就還沒對準；輪子朝左或朝右都算對準
                double offRad = rig.physics.headingRad + rig.physics.wheelAngleRad[i] - Math.PI / 2;
                if (Math.abs(Math.sin(offRad)) > Math.sin(Math.toRadians(8))) aimed = rig.physics.tSec - start;
            }
            bent = Math.max(bent, degreesApart(rig.physics.headingRad, startHeading));
            if (reach < 0 && rig.physics.vy > 1.6 && Math.abs(rig.physics.vx) < 0.2) reach = rig.physics.tSec - start;
        }
        return new double[]{reach, rig.physics.x - startX, bent, aimed};
    }

    /** 輪子朝前停著 → 往左全推 → {到 1 m/s 的時間 (s), 1 s 內往前偏多少 (cm)} */
    private static double[] startSideways(Rig rig) {
        rig.tele(0.5, 1, 0, 0);
        rig.tele(1.3, 0, 0, 0);
        double start = rig.physics.tSec, startX = rig.physics.x, reach = 9;
        while (rig.physics.tSec < start + 1) {
            rig.tele(0.001, 0, 1, 0);
            if (reach == 9 && rig.physics.vy > 1) reach = rig.physics.tSec - start;
        }
        return new double[]{reach, Math.abs(rig.physics.x - startX) * 100};
    }

    private static double[] forwardToBackLeft(Rig rig) {
        rig.tele(1.6, 1, 0, 0);
        double x = Math.cos(Math.toRadians(120)), y = Math.sin(Math.toRadians(120));
        double start = rig.physics.tSec, reach = -1;
        while (rig.physics.tSec < start + 1.5) {
            rig.tele(0.001, x, y, 0);
            if (reach < 0 && rig.physics.vx * x + rig.physics.vy * y > 1.5) reach = rig.physics.tSec - start;
        }
        return new double[]{reach};
    }

    /** 先往前（速度 0 = 停著），再推到指定方向 → 車頭最多被甩幾度；holdErrorDeg 不是 0 = 開鎖車頭，而且歪這麼多 */
    private static double[] flipEdge(Rig rig, double forward, double angleDeg, double holdErrorDeg) {
        rig.tele(1.6, forward, 0, 0);
        if (holdErrorDeg != 0) rig.drive.holdHeadingAt(rig.physics.headingRad + Math.toRadians(holdErrorDeg));
        double start = rig.physics.tSec, startHeading = rig.physics.headingRad, bent = 0;
        while (rig.physics.tSec < start + 1) {
            rig.tele(0.001, Math.cos(Math.toRadians(angleDeg)), Math.sin(Math.toRadians(angleDeg)), 0);
            bent = Math.max(bent, degreesApart(rig.physics.headingRad, startHeading));
        }
        return new double[]{bent};
    }

    /** 半速自轉 → 放開 0.1 s → 往前全推：1 s 內車頭又多轉幾度 */
    private static double[] spinThenPush(Rig rig) {
        rig.tele(0.7, 0, 0, 0.5);
        rig.tele(0.1, 0, 0, 0);
        double startHeading = rig.physics.headingRad, start = rig.physics.tSec, far = 0;
        while (rig.physics.tSec < start + 1) {
            rig.tele(0.001, 1, 0, 0);
            far = Math.max(far, degreesApart(rig.physics.headingRad, startHeading));
        }
        return new double[]{far};
    }

    /** 鎖車頭、歪 3°，全速放開 → 煞車途中最多離鎖定方向幾度 */
    private static double[] holdThenRelease(Rig rig) {
        rig.tele(1.6, 1, 0, 0);
        double target = rig.physics.headingRad + Math.toRadians(3), start = rig.physics.tSec, far = 0;
        rig.drive.holdHeadingAt(target);
        while (rig.physics.tSec < start + 2) {
            rig.tele(0.001, 0, 0, 0);
            far = Math.max(far, degreesApart(rig.physics.headingRad, target));
        }
        return new double[]{far};
    }

    private static double[] forwardToBack(Rig rig) {
        rig.tele(1.6, 1, 0, 0);
        rig.physics.resetPeaks();
        double start = rig.physics.tSec, startX = rig.physics.x, reach = -1, farthest = 0;
        while (rig.physics.tSec < start + 2) {
            rig.tele(0.001, -1, 0, 0);
            farthest = Math.max(farthest, rig.physics.x - startX);
            if (reach < 0 && rig.physics.vx < -1.6) reach = rig.physics.tSec - start;
        }
        return new double[]{reach, farthest, rig.physics.minBatteryVolts};
    }

    private static double[] halfStick(Rig rig) {
        rig.tele(1.8, 1, 0, 0);
        double start = rig.physics.tSec, reach = -1, after = 0;
        while (rig.physics.tSec < start + 0.5) {
            rig.tele(0.001, 0.5, 0, 0);
            after = rig.physics.vx;
            if (reach < 0 && after < 1.2) reach = rig.physics.tSec - start;
        }
        return new double[]{reach, after};
    }

    /** 斜向全速（輪子不在 0°，放開後輪子亂轉才看得出來）→ 放開；往旁邊偏 = 垂直於行進方向 */
    private static double[] releaseStick(Rig rig) {
        rig.tele(1.8, 0.6, 0.8, 0);
        double start = rig.physics.tSec, startX = rig.physics.x, stop = -1;
        double startY = rig.physics.y, startHeading = rig.physics.headingRad, power = 0;
        while (rig.physics.tSec < start + 1.5) {
            rig.tele(0.001, 0, 0, 0);
            if (stop < 0 && rig.speed() < 0.05) stop = rig.physics.tSec - start;
            if (rig.physics.tSec < start + 2 * kStickSec) continue;   // 手把還沒把「放開」送到
            for (int i = 0; i < 4; i++) power = Math.max(power, Math.abs(rig.hardware.getDrivePower(i)));
        }
        double dx = rig.physics.x - startX, dy = rig.physics.y - startY;
        return new double[]{stop, 0.6 * dx + 0.8 * dy, 100 * Math.abs(0.6 * dy - 0.8 * dx),
                degreesApart(rig.physics.headingRad, startHeading), power};
    }

    /** 全速前進，搖桿每 0.35 s 在左右 30° 之間換一次 → {3 s 內車頭最多擺幾度} */
    private static double[] weave(Rig rig) {
        rig.tele(1.2, 1, 0, 0);
        double start = rig.physics.tSec, startHeading = rig.physics.headingRad, bent = 0;
        while (rig.physics.tSec < start + 3) {
            double angle = Math.toRadians((int) ((rig.physics.tSec - start) / 0.35) % 2 == 0 ? 30 : -30);
            rig.tele(0.001, Math.cos(angle), Math.sin(angle), 0);
            bent = Math.max(bent, degreesApart(rig.physics.headingRad, startHeading));
        }
        return new double[]{bent};
    }

    /** 直走與原地轉都全推 2 s → {輪緣速度的比例, 直走時的驅動功率} */
    private static double[] straightVersusSpin(Rig rig) {
        rig.tele(2, 1, 0, 0);
        double straight = Math.abs(rig.physics.wheelMps[0]), power = Math.abs(rig.hardware.getDrivePower(0));
        rig.tele(1.5, 0, 0, 0);
        rig.tele(2, 0, 0, 1);
        return new double[]{straight / Math.abs(rig.physics.wheelMps[0]), power};
    }

    private static double[] releaseTurn(Rig rig) {
        rig.drive.toggleHeadingHold();
        rig.tele(1.2, 0, 0, 1);
        double start = rig.physics.tSec, stop = -1, farthest = -1e9;
        while (rig.physics.tSec < start + 2) {
            rig.tele(0.001, 0, 0, 0);
            farthest = Math.max(farthest, rig.physics.headingRad);
            if (stop < 0 && Math.abs(rig.physics.omega) < 0.2) stop = rig.physics.tSec - start;
        }
        return new double[]{stop, Math.toDegrees(farthest - rig.physics.headingRad)};
    }

    private static double[] reverseTurn(Rig rig) {
        rig.tele(1.2, 0, 0, 1);
        rig.physics.resetPeaks();
        double start = rig.physics.tSec, reach = -1;
        while (rig.physics.tSec < start + 2) {
            rig.tele(0.001, 0, 0, -1);
            if (reach < 0 && rig.physics.omega < -6) reach = rig.physics.tSec - start;
        }
        return new double[]{reach, rig.physics.minBatteryVolts};
    }

    private static double[] driveWhileTurning(Rig rig) {
        rig.tele(0.5, 1, 0, 0);
        double startX = rig.physics.x, startY = rig.physics.y;
        rig.tele(2.0, 1, 0, 0.6);
        return new double[]{Math.toDegrees(Math.abs(Math.atan2(rig.physics.y - startY, rig.physics.x - startX))), rig.physics.omega};
    }

    private static double[] driveWhileTurningSlowLoop(Rig rig) {
        rig.conditions.loopSec = 0.020;
        rig.tele(0.5, 1, 0, 0);
        double startX = rig.physics.x, startY = rig.physics.y;
        rig.tele(2.0, 1, 0, 1);
        return new double[]{Math.toDegrees(Math.abs(Math.atan2(rig.physics.y - startY, rig.physics.x - startX)))};
    }

    /** 鎖車頭、車頭歪 25° 的瞬間 Pinpoint 斷線，搖桿全放開 → 5 s 內車子自己轉了幾度 */
    private static double[] holdWhenPinpointDies(Rig rig) {
        rig.drive.holdHeadingAt(rig.physics.headingRad + Math.toRadians(25));
        rig.hardware.pinpointDead = true;
        double startHeading = rig.physics.headingRad;
        rig.tele(5.0, 0, 0, 0);
        return new double[]{Math.toDegrees(Math.abs(rig.physics.headingRad - startHeading))};
    }

    /** 左前輪轉向卡死、每圈 115 ms → {有沒有回報卡住, 6 s 內伺服有出力的時間比例} */
    private static double[] jammedPodSlowLoop(Rig rig) {
        rig.conditions.loopSec = 0.115;
        rig.physics.servoJammed[0] = true;
        double end = rig.physics.tSec + 6, reported = 0, pushing = 0;
        int count = 0;
        while (rig.physics.tSec < end) {
            rig.tele(0.001, 0, 1, 0);
            if (rig.swerve.getStalledPods().contains("FL")) reported = 1;
            if (Math.abs(rig.hardware.getTurnPower(0)) > 0.01) pushing++;
            count++;
        }
        return new double[]{reported, pushing / count};
    }

    private static double[] stickCircle(Rig rig) {
        rig.tele(1.2, 1, 0, 0);
        double start = rig.physics.tSec, lag = 0, speed = 0;
        int count = 0;
        while (rig.physics.tSec < start + 3) {
            double angle = Math.PI * (rig.physics.tSec - start);
            rig.tele(0.001, Math.cos(angle), Math.sin(angle), 0);
            if (rig.physics.tSec < start + 1) continue;
            lag += Math.toDegrees(SwerveMath.angleWrapRad(angle - Math.atan2(rig.physics.vy, rig.physics.vx)));
            speed += rig.speed();
            count++;
        }
        return new double[]{lag / count, speed / count};
    }

    private static double[] offsetsCrooked(Rig rig, double errorDeg) {
        Arrays.fill(rig.hardware.offsetErrorDeg, errorDeg);
        rig.tele(0.6, 1, 0, 0);
        double startX = rig.physics.x, startY = rig.physics.y;
        rig.tele(1.0, 1, 0, 0);
        return new double[]{Math.toDegrees(Math.abs(Math.atan2(rig.physics.y - startY, rig.physics.x - startX)))};
    }

    /** Pinpoint 兩個方向都填反：手動只能變得比較鈍，不可以開不快 */
    private static double[] podsReversed(Rig rig) {
        rig.hardware.xPodReversed = rig.hardware.yPodReversed = true;
        rig.tele(1.6, 1, 0, 0);
        return new double[]{rig.physics.vx};
    }

    /** 里程輪線掉了：速度讀到 0，手動一樣要能開 */
    private static double[] podsUnplugged(Rig rig) {
        rig.hardware.podsUnplugged = true;
        rig.tele(1.6, 1, 0, 0);
        return new double[]{rig.physics.vx};
    }

    /** 車頭朝後時全速往前開，途中按 A 重設視角：搖桿的「前」立刻變成反方向 */
    private static double[] resetViewWhileDriving(Rig rig) {
        rig.place(0, 0, 180);
        rig.tele(1.6, 1, 0, 0);
        rig.physics.resetPeaks();
        rig.pressA = true;
        rig.tele(1.5, 1, 0, 0);
        return new double[]{rig.physics.minBatteryVolts, rig.physics.slipMeters * 100};
    }

    /** 放開旋轉後 0.05 s 剛好壞讀一圈：不可以太早鎖車頭，不然車子會轉回來 */
    private static double[] badReadAfterTurn(Rig rig) {
        if (!rig.drive.isHeadingHoldEnabled()) rig.drive.toggleHeadingHold();
        rig.tele(1.2, 0, 0, 1);
        rig.tele(0.05 + kStickSec, 0, 0, 0);
        rig.hardware.pinpointDead = true;
        rig.tele(0.001, 0, 0, 0);
        rig.hardware.pinpointDead = false;
        double farthest = rig.physics.headingRad, end = rig.physics.tSec + 1.5;
        while (rig.physics.tSec < end) {
            rig.tele(0.001, 0, 0, 0);
            farthest = Math.max(farthest, rig.physics.headingRad);
        }
        return new double[]{Math.toDegrees(farthest - rig.physics.headingRad)};
    }

    /** 停著鎖車頭，被對手往前推 60 N 又帶一點扭轉（2 N·m）1.5 s → 被推走多遠 (m) */
    private static double[] shovedWhileHolding(Rig rig) {
        rig.drive.holdHeadingAt(rig.physics.headingRad);
        rig.tele(0.3, 0, 0, 0);
        double startX = rig.physics.x, startY = rig.physics.y, start = rig.physics.tSec, last = start;
        rig.physics.pushXNewtons = 60;
        while (rig.physics.tSec < start + 1.5) {
            rig.tele(0.001, 0, 0, 0);
            rig.physics.omega += 2.0 / rig.physics.inertiaKgM2 * (rig.physics.tSec - last);
            last = rig.physics.tSec;
        }
        return new double[]{Math.hypot(rig.physics.x - startX, rig.physics.y - startY)};
    }

    /** 對手一直往回推，駕駛一直往前推：馬達要用力頂回去，不可以順著對手退 */
    private static double[] pushedBack(Rig rig) {
        rig.physics.pushXNewtons = -80;
        rig.tele(0.6, 0, 0, 0);
        double power = 0;
        int count = 0;
        double start = rig.physics.tSec;
        while (rig.physics.tSec < start + 1.5) {
            rig.tele(0.001, 1, 0, 0);
            for (int i = 0; i < 4; i++) {
                power += rig.hardware.getDrivePower(i) * Math.cos(rig.swerve.getModule(i).getAngleRad()) / 4;
            }
            count++;
        }
        return new double[]{power / count, rig.physics.vx};
    }

    private static double[] jammedPod(Rig rig) {
        rig.tele(1.0, 1, 0, 0);
        rig.physics.servoJammed[0] = true;
        double start = rig.physics.tSec, startHeading = rig.physics.headingRad, bent = 0, reported = 0;
        while (rig.physics.tSec < start + 2) {
            rig.tele(0.001, 0, 1, 0);
            bent = Math.max(bent, Math.toDegrees(Math.abs(rig.physics.headingRad - startHeading)));
            if (rig.swerve.getStalledPods().contains("FL")) reported = 1;
        }
        return new double[]{bent, Math.max(0, rig.physics.vy), reported};
    }

    private static double[] pushWall(Rig rig) {
        double wallX = rig.physics.x + 0.5, force = 0;
        int count = 0;
        double start = rig.physics.tSec;
        while (rig.physics.tSec < start + 2) {
            rig.physics.pushXNewtons = SwerveDesktopSim.clamp(-6000 * (rig.physics.x - wallX) - 400 * rig.physics.vx, -400, 0);
            rig.tele(0.001, 1, 0, 0);
            if (rig.physics.tSec > start + 1) {
                force -= rig.physics.pushXNewtons;
                count++;
            }
        }
        rig.physics.pushXNewtons = 0;
        rig.tele(1.0, -1, 0, 0);
        return new double[]{force / count, wallX - rig.physics.x};
    }

    // =====================================================================
    // 7. 自動（SegmentCommand、PathFollower）
    // =====================================================================

    // 7-1 每條路線都要符合的標準
    // * kDriveKsPower 還沒量（= 0）時，最後幾度的小力氣推不動車，朝向會差到 6°，最後以「尾端逾時」結束；
    // * 這是已知的，所以先放寬；kS 量好填進 Constants 之後，這裡會自動變回嚴格的標準
    private static final boolean kKsMeasured = DriveConstants.kDriveKsPower > 0.0;
    private static final double kMaxErrorDeg = kKsMeasured ? 2.5 : 8.0;
    private static final double kMaxOvershootCm = 1.0, kMaxErrorCm = 2.0;
    private static final double kMaxLateralCm = 2.5, kMaxTrackDeg = 12, kMaxAccel = 3.2, kMaxDecel = 4.5;

    private static void checkAuto() {
        section("5. 自動：每種路徑形狀", String.format(Locale.US,
                "標準：過頭 ≤ %.0f cm、終點差 ≤ %.0f cm / %.1f°、偏離 ≤ %.1f cm、途中車頭差 ≤ %.0f°、加速 ≤ %.1f、減速 ≤ %.1f m/s²",
                kMaxOvershootCm, kMaxErrorCm, kMaxErrorDeg, kMaxLateralCm, kMaxTrackDeg, kMaxAccel, kMaxDecel));
        if (!kKsMeasured) {
            print("! kDriveKsPower 還是 0（還沒量）：最後幾度可能推不動，朝向標準先放寬到 8°，也允許尾端逾時。");
            print("  量好 kS 填進 Constants 後，標準會自動變回 2.5°、每段都要到點。");
        }
        print(pad("路線", 36) + "  時間s 過頭cm 終點cm 終點°  偏離cm 途中°  加速  減速  結束原因");
        for (SwerveDesktopSim.Route route : SwerveDesktopSim.kRoutes) {
            checkRoute(route.label, runRoute(new Rig(), route, "", 0));
        }

        // 7-1-1 重車、地板滑：旋轉的加速提前量給太多會轉過頭，再也推不回來
        SwerveDesktopSim.Route half = new SwerveDesktopSim.Route("", "", g -> new PathBuilder(0, 0, 0, g).turn(180));
        Conditions slow = new Conditions(), slippery = new Conditions();
        slow.loopSec = 0.025;
        slippery.friction = 0.02;
        Rig heavy = new Rig(slow, 0);
        heavy.physics.massKg = 16;
        heavy.physics.inertiaKgM2 = 0.40;
        check("原地 180°，車重 16 kg、一圈 25 ms", runRoute(heavy, half, "", 0).sec, "s", 1, 2.0);
        check("原地 180°，驅動摩擦只有 0.02", runRoute(new Rig(slippery, 0), half, "", 0).sec, "s", 1, 2.0);

        // 7-1-2 到點、正在確認停穩時車頭被撞歪：要自己轉回來才換下一段
        check("到點後車頭被撞歪 20°，換下一段時還差幾度", bumpAfterArrival(20), "°", 0, 10);

        // 繞一圈回到原點：一開始就在終點旁邊，不可以因此直接算「通過」
        check("繞一圈：第一段真的有跑完", runRoute(new Rig(), route("lap"), "", 0).sec, "s", 3, 9);
        check("車頭突然跳 180° 的寫法，INIT 會報錯", rejects(g -> new PathBuilder(0, 0, 0, g)
                .line(24, 0).passThrough().line(60, 0).tangentReversed()) ? 1 : 0, "", 1, 1);
        check("tangent 接 tangent 不會誤報", rejects(g -> new PathBuilder(0, 0, 0, g)
                .line(24, 0).tangent().passThrough().line(48, 24).tangent()) ? 1 : 0, "", 0, 0);

        // 「畫路線」網頁送來的文字，要跟手寫的 PathBuilder 算出同一條路線
        String drawnText = "start 24 16 0\nline 48 16\nspeed 1.2\npassThrough 0.8\nthen 0\n"
                + "curve 72 16 72 40\nheading 90\nthen 0.5\nturn 0\nspline 60 60 36 50 24 40\nheadingAt 0.2 45 0.6 0\n"
                + "arc 36 28 48 40\nfacePoint 36 40";
        PathBuilder drawn = SwerveDesktopSim.drawnRoute(drawnText, AutoGains.defaults());
        PathBuilder written = new PathBuilder(24, 16, 0, AutoGains.defaults())
                .line(48, 16).speed(1.2).passThrough(0.8).curve(new double[][]{{72, 16}}, 72, 40).heading(90).turn(0)
                .spline(new double[][]{{60, 60}, {36, 50}}, 24, 40).headingAt(new double[][]{{0.2, 45}, {0.6, 0}})
                .arc(36, 28, 48, 40).facePoint(36, 40);
        check("畫路線的文字跟手寫的 PathBuilder 是同一條", samePath(drawn, written) ? 1 : 0, "", 1, 1);
        // 網頁靠這個判斷滑鼠抓到哪一段：每段（含原地轉）都要有一份，而且頭尾相接
        List<List<double[]>> shapes = SwerveDesktopSim.shapePoints(drawnText, AutoGains.defaults());
        double gapInches = shapes.size() == 5 && shapes.get(2).isEmpty() ? 0 : 999;
        double[] end = {24, 16};
        for (List<double[]> points : shapes) {
            if (points.isEmpty()) continue;
            gapInches = Math.max(gapInches, Math.hypot(points.get(0)[0] - end[0], points.get(0)[1] - end[1]));
            end = points.get(points.size() - 1);
        }
        check("畫路線每一段的點頭尾相接，差最多", gapInches, "in", 0, 0.01);
        double[] expectedDeg = {0, 90, 0, 0, 180};   // 維持、轉到 90、原地轉回 0、途中轉到 0、在 (48, 40) 看著 (36, 40)
        List<Double> headings = SwerveDesktopSim.endHeadingsDeg(drawnText, AutoGains.defaults());
        double worstDeg = headings.size() == expectedDeg.length ? 0 : 999;
        for (int i = 0; i < expectedDeg.length && worstDeg < 999; i++) {
            double errorRad = SwerveMath.angleWrapRad(Math.toRadians(headings.get(i) - expectedDeg[i]));
            worstDeg = Math.max(worstDeg, Math.abs(Math.toDegrees(errorRad)));
        }
        check("畫路線每一段走完時的車頭，差最多", worstDeg, "°", 0, 0.5);
        // 動畫：另外一台車跑完整條路線，跑完要把控制程式的時鐘還回去
        java.util.function.LongSupplier clock = SwerveModule.nanoClock;
        List<double[]> film = new ArrayList<>();
        SwerveDesktopSim.AutoRun filmed = SwerveDesktopSim.driveDrawn(drawnText, film, AutoGains.defaults());
        double[] first = film.get(0), last = film.get(film.size() - 1);
        check("畫路線的動畫：跑完，時鐘還回去", filmed.state == SwerveDesktopSim.AutoRun.State.DONE
                && SwerveModule.nanoClock == clock ? 1 : 0, "", 1, 1);
        check("畫路線的動畫：開頭離起點", Math.hypot(first[0] - 24, first[1] - 16), "in", 0, 0.1);
        check("畫路線的動畫：結尾離終點", Math.hypot(last[0] - 48, last[1] - 40), "in", 0, 1);

        section("   被干擾時", "推 = 側面推開約 20 cm；擋 = 按在原地；壞讀 = Pinpoint 連續 3 圈讀不到");
        SwerveDesktopSim.Route line = route("line60"), turn = route("turn90"), jumps = route("jumps"), curve = route("scurve");
        checkEvent("直線 60 in，被推開", runRoute(new Rig(), line, "push", 0));
        checkEvent("S 曲線，被推開", runRoute(new Rig(), curve, "push", 0));
        checkEvent("直線 60 in，擋住 1.5 s", runRoute(new Rig(), line, "block", 1.5));
        checkEvent("連續大跳，擋住 1 s", runRoute(new Rig(), jumps, "block", 1.0));
        checkEvent("原地 90°，車頭被抓住 1 s", runRoute(new Rig(), turn, "grab", 1.0));
        checkEvent("直線 60 in，Pinpoint 壞讀", runRoute(new Rig(), line, "bad", 0));

        Outcome forever = runRoute(new Rig(), line, "block", 30);
        check("一直被擋住：多久後放棄這段", forever.sec, "s", 1.5, 12);
        check("一直被擋住：結束原因是段逾時", forever.segmentTimeouts, "段", 1, 1);
        // 第一段被擋住放棄後，接著的原地轉要真的原地轉
        SwerveDesktopSim.Route thenTurn = new SwerveDesktopSim.Route("", "", g -> new PathBuilder(0, 0, 0, g).line(60, 0).turn(90));
        Rig blocked = new Rig();
        Outcome turned = runRoute(blocked, thenTurn, "block", forever.sec - 0.6);
        check("被擋住放棄後原地轉：又開走多遠", turned.afterDeadCm, "cm", 0, 10);
        check("被擋住放棄後原地轉：朝向誤差", degreesApart(blocked.physics.headingRad, Math.PI / 2), "°", 0, kMaxErrorDeg);

        Outcome dead = runRoute(new Rig(), line, "dead", 0);
        // * 0.2 s 才確定斷線，加上煞車，約 58 cm；kS 量好填進去後車速比較準，會到 62 cm
        check("Pinpoint 斷線：斷線後又走多遠", dead.afterDeadCm, "cm", 0, 65);
        check("Pinpoint 斷線：進入停車狀態", dead.fault ? 1 : 0, "", 1, 1);
        check("Pinpoint 斷線：最後的車速", dead.finalMps, "m/s", 0, 0.05);
        dead = runRoute(new Rig(), line, "unplug", 0);
        check("里程輪線掉了：之後又走多遠", dead.afterDeadCm, "cm", 0, 60);
        check("里程輪線掉了：進入停車狀態", dead.fault ? 1 : 0, "", 1, 1);
    }

    /** 一次路線的成績：各段取最差 */
    /** 第一段到點後把車頭轉歪，回傳換到第二段時車頭還差幾度 */
    private static double bumpAfterArrival(double bumpDeg) {
        Rig rig = new Rig();
        AutoGains gains = AutoGains.defaults();
        PathBuilder builder = new PathBuilder(0, 0, 0, gains).line(24, 0).line(24, 24);
        SwerveDesktopSim.placeRobot(rig.physics, rig.hardware, rig.swerve, builder.getStartPose());
        rig.swerve.setVoltageCompensation(DriveConstants.kAutoVoltageCompensation);
        SwerveDesktopSim.AutoRun run = new SwerveDesktopSim.AutoRun(rig.swerve, rig.physics, builder.build(), gains);
        double bumpedDeg = 0;
        while (run.isRunning() && run.index == 0) {
            rig.swerve.periodic();
            run.step(Rig.kLoopSec);
            PathFollower follower = run.commands.get(0).getFollower();
            boolean arrived = follower.getElapsedSec() > 0.5 && follower.getDistanceToEndMeters() < 0.008 && rig.speed() < 0.1;
            if (bumpedDeg < bumpDeg && (bumpedDeg > 0 || arrived)) {   // 大約 0.1 s 內轉歪
                bumpedDeg += 2;
                rig.physics.headingRad += Math.toRadians(2);
            }
            rig.advance();
        }
        return bumpedDeg < bumpDeg ? 999 : Math.abs(run.results.get(0).errorDeg);
    }

    private static final class Outcome {
        double sec, overshootCm, errorCm, errorDeg, lateralCm, trackDeg, accel, decel, afterDeadCm, finalMps;
        int endTimeouts, segmentTimeouts;
        boolean fault, finished;
        String results = "";
    }

    private static void checkRoute(String name, Outcome o) {
        boolean ok = isGood(o) && o.lateralCm <= kMaxLateralCm && o.trackDeg <= kMaxTrackDeg && o.accel <= kMaxAccel && o.decel <= kMaxDecel;
        printOutcome(name, o, ok);
    }

    /** 被干擾時，離開路徑與加減速都是被推的，只看最後有沒有乖乖停在終點 */
    private static void checkEvent(String name, Outcome o) {
        printOutcome(name, o, isGood(o));
    }

    private static boolean isGood(Outcome o) {
        return o.finished && o.segmentTimeouts == 0 && (o.endTimeouts == 0 || !kKsMeasured) && o.overshootCm <= kMaxOvershootCm
                && o.errorCm <= kMaxErrorCm && o.errorDeg <= kMaxErrorDeg;
    }

    private static void printOutcome(String name, Outcome o, boolean ok) {
        print(pad(name, 36) + String.format(Locale.US, " %6.2f %6.2f %6.2f %5.2f %7.2f %5.1f %5.1f %5.1f  %s",
                o.sec, o.overshootCm, o.errorCm, o.errorDeg, o.lateralCm, o.trackDeg, o.accel, o.decel, o.results) + mark(ok));
        count(name, ok);
    }

    /** true = 這種寫法在建路徑時就會報錯 */
    private static boolean rejects(Function<AutoGains, PathBuilder> route) {
        try {
            route.apply(AutoGains.defaults()).build();
            return false;
        } catch (IllegalArgumentException expected) {
            return true;
        }
    }

    /** 兩條路線的段數、經過的點、終點朝向、計畫時間都一樣 */
    private static boolean samePath(PathBuilder a, PathBuilder b) {
        List<PathSegment> first = a.build(), second = b.build();
        boolean same = first.size() == second.size()
                && Arrays.equals(PathSegment.outline(first), PathSegment.outline(second));
        for (int i = 0; same && i < first.size(); i++) {
            same = first.get(i).targetPose.getHeading() == second.get(i).targetPose.getHeading()
                    && PathFollower.plannedSec(first.get(i), 0, AutoGains.defaults())
                    == PathFollower.plannedSec(second.get(i), 0, AutoGains.defaults());
        }
        return same;
    }

    private static SwerveDesktopSim.Route route(String id) {
        for (SwerveDesktopSim.Route route : SwerveDesktopSim.kRoutes) {
            if (route.id.equals(id)) return route;
        }
        throw new IllegalArgumentException(id);
    }

    /** 跑完一條路線；event 在出發 0.7 s 後發生 */
    private static Outcome runRoute(Rig rig, SwerveDesktopSim.Route route, String event, double eventSec) {
        AutoGains gains = AutoGains.defaults();
        PathBuilder builder = route.builder.apply(gains);
        SwerveDesktopSim.placeRobot(rig.physics, rig.hardware, rig.swerve, builder.getStartPose());
        rig.swerve.setVoltageCompensation(DriveConstants.kAutoVoltageCompensation);
        SwerveDesktopSim.AutoRun run = new SwerveDesktopSim.AutoRun(rig.swerve, rig.physics, builder.build(), gains);

        // 7-2 每圈：干擾 → 控制 → 物理
        Outcome o = new Outcome();
        RobotPhysics p = rig.physics;
        double start = p.tSec, holdX = 0, holdY = 0, holdHeading = 0;
        int badReads = 0;
        boolean began = false;
        while (run.isRunning() && p.tSec < start + 40) {
            double t = p.tSec - start - 0.7;
            boolean active = t >= 0 && t < eventSec;
            if (t >= 0 && !began) {
                began = true;
                holdX = p.x;
                holdY = p.y;
                holdHeading = p.headingRad;
            }
            p.pushXNewtons = event.equals("block") && active ? SwerveDesktopSim.holdForce(holdX - p.x, p.vx) : 0;
            p.pushYNewtons = event.equals("block") && active ? SwerveDesktopSim.holdForce(holdY - p.y, p.vy) : 0;
            if (event.equals("push") && t >= 0 && t < SwerveDesktopSim.kPushSec) p.pushYNewtons = SwerveDesktopSim.kPushNewtons;
            if (event.equals("bad")) rig.hardware.pinpointDead = t >= 0 && badReads++ < 3;
            if (event.equals("dead")) rig.hardware.pinpointDead = t >= 0;
            if (event.equals("unplug")) rig.hardware.podsUnplugged = t >= 0;
            rig.swerve.periodic();
            run.step(rig.conditions.loopSec);
            rig.advance();
            if (event.equals("grab") && active) {   // 車頭被抓住：轉不動
                p.headingRad = holdHeading;
                p.omega = 0;
            }
        }

        // 7-3 停車後再等 0.6 s，看最後有沒有停住
        p.pushXNewtons = p.pushYNewtons = 0;
        for (int k = 0; k < 50; k++) {
            rig.swerve.periodic();
            rig.swerve.stopModules();
            rig.advance();
        }
        for (SwerveDesktopSim.SegmentResult r : run.results) {
            PathFollower.Result result = r.command.getFollower().getResult();
            o.overshootCm = Math.max(o.overshootCm, r.overshootCm);
            if (result != PathFollower.Result.PASSED) {   // passThrough 的段本來就不停在終點，不算誤差
                o.errorCm = Math.max(o.errorCm, r.errorCm);
                o.errorDeg = Math.max(o.errorDeg, Math.abs(r.errorDeg));
            }
            o.lateralCm = Math.max(o.lateralCm, r.lateralCm);
            o.trackDeg = Math.max(o.trackDeg, r.trackDeg);
            o.accel = Math.max(o.accel, r.maxAccelMps2);
            o.decel = Math.max(o.decel, r.maxDecelMps2);
            if (result == PathFollower.Result.END_TIMEOUT) o.endTimeouts++;
            if (result == PathFollower.Result.SEGMENT_TIMEOUT) o.segmentTimeouts++;
            o.results += resultText(result) + " ";
        }
        o.sec = run.elapsedSec;
        o.finished = run.state == SwerveDesktopSim.AutoRun.State.DONE;
        o.fault = run.state == SwerveDesktopSim.AutoRun.State.FAULT;
        o.afterDeadCm = 100 * Math.hypot(p.x - holdX, p.y - holdY);
        o.finalMps = rig.speed();
        return o;
    }

    private static String resultText(PathFollower.Result result) {
        switch (result) {
            case ARRIVED: return "到點";
            case PASSED: return "通過";
            case END_TIMEOUT: return "尾端逾時";
            case SEGMENT_TIMEOUT: return "段逾時";
            default: return "沒跑完";
        }
    }

    /** 7-3 Pedro 自動：跑 Swerve_Autonomous 用的同一份 PedroConstants */
    private static void checkPedro() {
        section("   Pedro 自動", "全速，車頭固定朝前；離線 = 幾組亂數的平均");
        // 用 Pedro 預設的公式，斜走 45° 會多算 41%
        double decel = PedroConstants.kNaturalDecelInPerSec2;
        double diagonal = PedroConstants.createDrivetrain(new SimHardware(new RobotPhysics(), 0))
                .interpolateAcceleration(decel, decel, Math.PI / 4);
        check("斜走 45° 的減速度 ÷ 直走", diagonal / decel, "", 0.99, 1.01);

        // 預測位置沒有跟著路線時：斜直線約 3.6 in、曲線約 5.1 in
        com.pedropathing.math.Pose start = com.pedropathing.math.Pose.zero();
        checkPedroPath("斜 22° 直線 59 in", com.pedropathing.api.Paths.line(start,
                new com.pedropathing.math.Pose(55, 22, 0)).constant(0), 3.0);
        checkPedroPath("左彎 90°", com.pedropathing.api.Paths.curve(start, new com.pedropathing.math.Pose(36, 0, 0),
                new com.pedropathing.math.Pose(36, 36, 0)).constant(0), 3.8);
        checkDrawnPedro();
    }

    /** 自動路徑網頁選 Pedro：畫的路線真的跑得完、限速換算對、借用過的設定有還原 */
    private static void checkDrawnPedro() {
        String text = "start 24 16 0\nline 48 16\nspeed 1.2\npassThrough 0.8\ncurve 72 16 72 40\nheading 90\nthen 0.5\n"
                + "spline 60 60 36 50 24 40\nheadingAt 0.2 45 0.6 0\nline 24 80\ntangent";
        PedroRoute.Params params = new PedroRoute.Params();
        params.maxSpeedInPerSec = 60;
        params.naturalDecelInPerSec2 = 25;
        params.brakeAtEnd = !PedroConstants.kBrakeAtEnd;
        java.util.function.LongSupplier clock = SwerveModule.nanoClock;
        com.pedropathing.algorithm.ForesightConfig config = PedroConstants.foresightConfig;
        double brakeBefore = config.quadraticBrakeCoefficients.get().get(0, 0), decelBefore = config.naturalForwardDeceleration.get();
        PedroRoute.withParams(params, algorithm -> new PedroRoute(text).drive(algorithm, 0.012, 2, 60));
        check("畫的路線用 Pedro 跑完，設定與時鐘都還原", SwerveModule.nanoClock == clock
                && config.maxAchievableForwardVelocity.get() == PedroConstants.kMaxSpeedInPerSec
                && config.naturalForwardDeceleration.get() == decelBefore
                && config.quadraticBrakeCoefficients.get().get(0, 0) == brakeBefore
                && config.brakeAtEnd.get() == PedroConstants.kBrakeAtEnd ? 1 : 0, "", 1, 1);

        PedroRoute[] route = new PedroRoute[1];
        PedroRoute.Run run = PedroRoute.withParams(new PedroRoute.Params(), algorithm ->
                (route[0] = new PedroRoute(text)).drive(algorithm, 0.012, 2, 60));
        double[] first = run.points.get(0);
        check("畫的路線：每一段都到點", run.finished && run.timeouts == 0 ? 1 : 0, "", 1, 1);
        check("畫的路線：不停車的兩段合成一個 addStep()", route[0].steps.size(), "個", 3, 3);
        check("畫的路線：開頭離起點", Math.hypot(first[0] - 24, first[1] - 16), "in", 0, 0.1);
        check("畫的路線：每段終點最多差", run.errorCm, "cm", 0, 3);
        double[] headsDeg = {0, 90, 0, 90};   // 維持、轉到 90、途中轉到 0、朝前進方向（往 +y）
        double worstDeg = 0;
        for (int i = 0; i < headsDeg.length; i++) {
            worstDeg = Math.max(worstDeg, degreesApart(Math.toRadians(route[0].headsDeg.get(i)), Math.toRadians(headsDeg[i])));
        }
        check("畫的路線：每段走完時的車頭，差最多", worstDeg, "°", 0, 0.5);

        // * 修正力道小時停不進 0.5 in，實車靠「在終點附近超過 0.3 s」算到點；模擬不能把這個算成逾時
        PedroRoute.Params weak = new PedroRoute.Params();
        weak.translationP = 0.1;
        check("畫的路線：平移 P 只有 0.1，逾時", PedroRoute.withParams(weak, algorithm ->
                new PedroRoute("start 24 16 0\nline 48 16\nheading 90\nline 60 16").drive(algorithm, 0.012, 2, 60)).timeouts, "段", 0, 0);

        // 限速：網頁填 m/s，Pedro 收的是另一種比例
        PedroRoute.Run slow = PedroRoute.withParams(new PedroRoute.Params(), algorithm ->
                new PedroRoute("start 10 20 0\nline 130 20\nspeed 0.8").drive(algorithm, 0.012, 2, 60));
        double topMps = 0;
        for (double[] point : slow.points) topMps = Math.max(topMps, point[3]);
        check("畫的路線：限速 0.8 m/s，最快跑到", topMps, "m/s", 0.6, 1.0);
    }

    private static void checkPedroPath(String name, com.pedropathing.paths.Path path, double maxLateralIn) {
        final int seeds = 6;
        final double loopSec = 0.012;
        double lateralIn = 0.0, worstEndIn = 0.0;
        for (int seed = 0; seed < seeds; seed++) {
            RobotPhysics physics = new RobotPhysics();
            SimHardware hardware = new SimHardware(physics, seed);
            com.pedropathing.follower.Follower follower = PedroConstants.create(hardware);
            follower.follow(path);
            double farthest = 0.0, t = 0.0;
            com.pedropathing.math.Vector2D at = null;
            while (physics.tSec < 3.5) {
                follower.update(loopSec);
                hardware.advance(loopSec);
                at = com.pedropathing.math.Vector2D.cartesian(DistanceUnit.METER.toInches(physics.x), DistanceUnit.METER.toInches(physics.y));
                t = path.curve.closestParameter(at, t);
                if (t < 0.999) farthest = Math.max(farthest, at.distance(path.curve.get(t)));
            }
            lateralIn += farthest / seeds;
            worstEndIn = Math.max(worstEndIn, at.distance(path.endPose().toVector2D()));
        }
        check(name + "，離線最遠", lateralIn, "in", 0, maxLateralIn);
        check(name + "，停下來離終點", worstEndIn, "in", 0, 0.7);
    }

    /** 7-4 起步：輪子朝前停著，路線往別的方向出發 → 輪子要先轉好才可以給驅動功率（自寫、Pedro 都要） */
    private static void checkLaunch() {
        section("   起步先對輪", "輪子一開始都朝正前方；開始出力時 = 第一次給驅動功率的那一圈，偏 = 離開直線多遠");
        for (double directionDeg : new double[]{0, 45, 90, 180, -135}) {
            double rad = Math.toRadians(directionDeg);
            double xInches = 36 * Math.cos(rad), yInches = 36 * Math.sin(rad);

            // 自寫自動：跟 Swerve_PoseAuto 一樣用 SegmentCommand
            Rig rig = new Rig();
            AutoGains gains = AutoGains.defaults();
            PathBuilder builder = new PathBuilder(0, 0, 0, gains).line(xInches, yInches);
            SwerveDesktopSim.placeRobot(rig.physics, rig.hardware, rig.swerve, builder.getStartPose());
            rig.swerve.setVoltageCompensation(DriveConstants.kAutoVoltageCompensation);
            SwerveDesktopSim.AutoRun run = new SwerveDesktopSim.AutoRun(rig.swerve, rig.physics, builder.build(), gains);
            checkLaunch(String.format(Locale.US, "自寫，往 %.0f°", directionDeg), rig.physics, rig.hardware, rad, () -> {
                rig.swerve.periodic();
                run.step(Rig.kLoopSec);
                rig.advance();
            });

            // Pedro：跟 Swerve_Autonomous 一樣用 PedroConstants.create()
            RobotPhysics physics = new RobotPhysics();
            SimHardware hardware = new SimHardware(physics, 0);
            com.pedropathing.follower.Follower follower = PedroConstants.create(hardware);
            follower.follow(com.pedropathing.api.Paths.line(com.pedropathing.math.Pose.zero(),
                    new com.pedropathing.math.Pose(xInches, yInches, 0)).constant(0));
            checkLaunch(String.format(Locale.US, "Pedro，往 %.0f°", directionDeg), physics, hardware, rad, () -> {
                follower.update(0.012);
                hardware.advance(0.012);
            });
        }
    }

    /** 7-5 起步的兩個陷阱：Pedro 停著先大轉車頭、自寫的短路段剛好有一顆輪子卡住 */
    private static void checkLaunchTraps() {
        // * 對輪時如果連旋轉速度也當成 0，Pedro 就不會提早煞住旋轉，90° 會轉過頭 30° 以上
        for (double turnDeg : new double[]{45, 90, 135}) {
            double turnRad = Math.toRadians(turnDeg), overshootDeg = 0;
            for (int seed = 0; seed < 6; seed++) {
                RobotPhysics physics = new RobotPhysics();
                SimHardware hardware = new SimHardware(physics, seed);
                com.pedropathing.follower.Follower follower = PedroConstants.create(hardware);
                follower.follow(com.pedropathing.api.Paths.line(com.pedropathing.math.Pose.zero(),
                        new com.pedropathing.math.Pose(24, 0, turnRad)).constant(turnRad));
                while (physics.tSec < 3) {
                    follower.update(0.012);
                    hardware.advance(0.012);
                    overshootDeg = Math.max(overshootDeg, Math.toDegrees(physics.headingRad - turnRad));
                }
            }
            check(String.format(Locale.US, "Pedro，出發時車頭要轉 %.0f°，轉過頭", turnDeg), overshootDeg, "°", 0, 10);
        }

        // * 對輪的時間如果算進「推不動」，車子還沒動就會被當成到點，終點動作會照做
        Rig rig = new Rig();
        AutoGains gains = AutoGains.defaults();
        PathBuilder builder = new PathBuilder(0, 0, 0, gains).line(1.5, 0);
        SwerveDesktopSim.placeRobot(rig.physics, rig.hardware, rig.swerve, builder.getStartPose());
        rig.physics.wheelAngleRad[0] += Math.toRadians(25);
        rig.physics.servoJammed[0] = true;
        for (int i = 0; i < 5; i++) {   // 輪向會濾掉突然的跳動，要讀幾圈才跟上，不然會以為已經對準
            rig.swerve.periodic();
            rig.advance();
        }
        SwerveDesktopSim.AutoRun run = new SwerveDesktopSim.AutoRun(rig.swerve, rig.physics, builder.build(), gains);
        while (run.isRunning() && rig.physics.tSec < 10) {
            rig.swerve.periodic();
            run.step(Rig.kLoopSec);
            rig.advance();
        }
        check("自寫，3.8 cm 短路段、左前輪卡在 25°，走了", 100 * rig.physics.x, "cm", 1, 5);
    }

    private static void checkLaunch(String name, RobotPhysics physics, SimHardware hardware, double directionRad, Runnable step) {
        double startSec = physics.tSec, powerSec = -1, errorDeg = 999, sideCm = 0;
        while (physics.tSec < startSec + 1.2) {
            double[] angleRad = physics.wheelAngleRad.clone();
            step.run();
            double power = 0;
            for (int i = 0; i < 4; i++) power = Math.max(power, Math.abs(hardware.getDrivePower(i)));
            if (powerSec < 0 && power > 0) {
                powerSec = physics.tSec - startSec;
                errorDeg = 0;
                for (double rad : angleRad) {   // 輪子正反兩面都算對準
                    errorDeg = Math.max(errorDeg, Math.toDegrees(Math.asin(Math.abs(Math.sin(rad - directionRad)))));
                }
            }
            sideCm = Math.max(sideCm, 100 * Math.abs(physics.y * Math.cos(directionRad) - physics.x * Math.sin(directionRad)));
        }
        // 門檻之外多留 5.5°：這一圈的時間與轉過頭
        check(name + "，開始出力時輪子最多差", errorDeg, "°", 0, Math.toDegrees(ModuleConstants.kStartAlignedRad) + 5.5);
        check(name + "，開始出力的時間", powerSec, "s", 0, 0.65);
        check(name + "，1.2 s 內偏離直線", sideCm, "cm", 0, 2.5);
        check(name + "，1.2 s 走了", 100 * (physics.x * Math.cos(directionRad) + physics.y * Math.sin(directionRad)), "cm", 40, 200);
    }

    // =====================================================================
    // 8. 條件變動
    // =====================================================================

    private static void checkVariations() {
        section("6. 條件變動：假設值不準時還能不能用", "標準比較寬，只抓「換個條件就壞掉」；轉 90° 進到 5° 內就算；* 是超出標準的格子");
        String[] names = {"轉90°ms", "過衝°", "轉左s", "甩偏°", "放開m", "過頭cm", "終點cm", "終點°", "減速", "逾時段"};
        double[] limits = {700, 8, 1.0, 12, 0.7, 2.5, 3.0, kMaxErrorDeg * 1.2, 6.5, kKsMeasured ? 0 : 2};
        StringBuilder head = new StringBuilder(pad("條件", 26)), limitRow = new StringBuilder(pad("標準（≤）", 26));
        for (int i = 0; i < names.length; i++) {
            head.append(padLeft(names[i], 9));
            limitRow.append(padLeft(String.format(Locale.US, "%.1f", limits[i]), 9));
        }
        print(head.toString());
        print(limitRow.toString());

        checkCondition("平常", limits, new Conditions());
        for (double[] servo : new double[][]{{0.05, 0.34}, {0.09, 0.34}, {0.07, 0.45}}) {   // {起動功率, 全速功率}
            for (double loopSec : new double[]{0.008, 0.012, 0.025}) {
                Conditions c = new Conditions();
                c.servoBreakaway = servo[0];
                c.servoFullPower = servo[1];
                c.loopSec = loopSec;
                checkCondition(String.format(Locale.US, "伺服 %.2f ~ %.2f、一圈 %.0f ms",
                        servo[0], servo[1], loopSec * 1000), limits, c);
            }
        }
        for (double friction : new double[]{0.04, 0.10}) {
            Conditions c = new Conditions();
            c.friction = friction;
            checkCondition(String.format(Locale.US, "驅動摩擦 %.2f", friction), limits, c);
        }
        Conditions brakes = new Conditions();
        brakes.hubCoasts = false;
        checkCondition("Hub 收油會煞車（非滑行）", limits, brakes);
    }

    private static void checkCondition(String name, double[] limits, Conditions c) {
        // 8-1 輪子、手動
        Turn turn = turnTo(new Rig(c, 0), 0, 90, false, 5);
        double[] left = forwardToLeft(new Rig(c, 0));
        double[] release = releaseStick(new Rig(c, 0));
        // 8-2 自動：四條路線取最差
        Outcome worst = new Outcome();
        for (String id : new String[]{"line24", "line24x180", "jumps", "zigzag"}) {
            Outcome o = runRoute(new Rig(c, 0), route(id), "", 0);
            worst.overshootCm = Math.max(worst.overshootCm, o.overshootCm);
            worst.errorCm = Math.max(worst.errorCm, o.errorCm);
            worst.errorDeg = Math.max(worst.errorDeg, o.errorDeg);
            worst.decel = Math.max(worst.decel, o.decel);
            worst.endTimeouts += o.endTimeouts + 10 * o.segmentTimeouts + (o.finished ? 0 : 10);
        }
        double[] values = {turn.settleMs, turn.overshootDeg, left[0] < 0 ? 9.99 : left[0], left[2], release[1],
                worst.overshootCm, worst.errorCm, worst.errorDeg, worst.decel, worst.endTimeouts};
        StringBuilder row = new StringBuilder(pad(name, 26));
        boolean ok = true;
        for (int i = 0; i < values.length; i++) {
            boolean good = values[i] <= limits[i];
            ok &= good;
            row.append(padLeft(String.format(Locale.US, i == 0 || i == 9 ? "%.0f" : "%.2f", values[i]) + (good ? "" : "*"), 9));
        }
        print(row + mark(ok));
        count(name, ok);
    }

    // =====================================================================
    // 9. 砲台（Turret 的兩端極限）、飛輪的距離表
    // =====================================================================

    private static void checkTurret() {
        section("7. 砲台 Turret：只在量到的兩端之間轉", "停在 / 轉過的最小、最大角度；目標在轉不到的地方就停在最近的一端");
        // * 90° → -110°：抄近路只要 160°，但會穿過轉不到的那一段
        checkTurretMove(-115, 95, 90, -110, -110);
        checkTurretMove(-115, 95, -110, 90, 90);
        checkTurretMove(-115, 95, 0, 130, 92);
        checkTurretMove(-115, 95, 0, -150, -112);
        // * 有一端超過 180°：190° 跟 -170° 是同一個方向
        checkTurretMove(-40, 200, 0, -170, 190);
        // * 接近一整圈（實車約 350°）：170° → -170° 只差 20°，但那 10° 轉不過去，要繞遠路
        checkTurretMove(-175, 175, 170, -170, -170);
        checkTurretMove(-175, 175, -170, 170, 170);
        checkTurretMove(-175, 175, 0, 180, 172);
        // * 沒有極限：走最短的方向，跟以前一樣
        checkTurretMove(-180, 180, 90, -110, 250);
        // * 模擬器畫面上的單砲台、雙砲台：各自的轉軸都要瞄準同一個目標
        checkTurretRig(-1.5, 0.0);
        checkTurretRig(3.5, 0.0);
        checkTurretRig(-3.5, 0.0);
        checkTurretRig(5.0, -6.0);
        checkGoalSwitch();
        checkPairAim();
    }

    /** 兩個瞄準點：過了半場才換到那一半的點，停在半場線上不會來回跳；紅方是藍方轉 180° */
    private static void checkGoalSwitch() {
        double[] left = {55.5, 59.0}, right = {88.5, 59.0};
        check("藍方在左半場，瞄準 x", AimTarget.goalInHalf(Alliance.BLUE, -1, left, right)[0], "in", 55.5, 55.5);
        check("藍方在右半場，瞄準 x", AimTarget.goalInHalf(Alliance.BLUE, 1, left, right)[0], "in", 88.5, 88.5);
        check("紅方在左半場，瞄準 x", AimTarget.goalInHalf(Alliance.RED, -1, left, right)[0], "in", 55.5, 55.5);
        check("紅方在右半場，瞄準 x", AimTarget.goalInHalf(Alliance.RED, 1, left, right)[0], "in", 88.5, 88.5);
        check("紅方瞄準 y", AimTarget.goalInHalf(Alliance.RED, 1, left, right)[1], "in", 85.0, 85.0);
        double toRight = Double.NaN, toLeft = Double.NaN;
        int half = AimTarget.pickHalf(20, 0), switches = 0;
        for (double x = 20; x <= 124; x += 0.5) {
            if (AimTarget.pickHalf(x, half) != half) { half = -half; toRight = x; }
        }
        for (double x = 124; x >= 20; x -= 0.5) {
            if (AimTarget.pickHalf(x, half) != half) { half = -half; toLeft = x; }
        }
        for (int i = 0; i < 100; i++) {
            int next = AimTarget.pickHalf(72 + (i % 2 == 0 ? 2 : -2), half);
            if (next != half) switches++;
            half = next;
        }
        check("往右開，換瞄準點時的 x", toRight, "in", 72, 76);
        check("往左開，換瞄準點時的 x", toLeft, "in", 68, 72);
        check("在半場線上 ±2 in 晃，換了幾次", switches, "次", 0, 0);
        // * 現場微調：不管哪個聯盟、哪個半場，「遠」都是往場地中央，「左」都是面對開口的左邊，而且只動現在瞄的那一個
        int wrong = 0;
        for (Alliance alliance : Alliance.values()) {
            for (int side : new int[]{-1, 1}) {
                double[] blueLeft = left.clone(), blueRight = right.clone();
                double[] before = AimTarget.goalInHalf(alliance, side, blueLeft, blueRight).clone();
                double[] other = AimTarget.goalInHalf(alliance, -side, blueLeft, blueRight).clone();
                AimTarget.nudgeGoal(alliance, side, blueLeft, blueRight, 0.5, 1.0);
                double[] after = AimTarget.goalInHalf(alliance, side, blueLeft, blueRight);
                if (after[0] - before[0] != -0.5 * side || after[1] - before[1] != -1.0 * side) wrong++;
                if (!Arrays.equals(other, AimTarget.goalInHalf(alliance, -side, blueLeft, blueRight))) wrong++;
            }
        }
        check("現場微調，移錯方向或移到另一個 CELL", wrong, "次", 0, 0);
    }

    /** 雙砲台：車子在整個場地各處、原地轉兩圈，兩條瞄準線不可以交叉，也不可以比設定的近（開口不夠寬時例外，要報出實際的距離） */
    private static void checkPairAim() {
        double[] blueLeft = {55.5, 59.0}, blueRight = {88.5, 59.0};
        double[][] offsets = {{3.5, 0.0, -3.5, 0.0}, {0.0, 3.5, 0.0, -3.5}, {3.5, 3.0, -3.5, -3.0}};   // 前後、左右、斜對角
        Random noise = new Random(1);
        int cases = 0, crossed = 0, outside = 0, wrongGap = 0, extraSwaps = 0;
        double frontGapInches = Double.POSITIVE_INFINITY;   // 正面 ±45° 以內隔最近的一次
        for (Alliance alliance : Alliance.values()) {
            for (double x = 9; x <= 135; x += 9) {
                for (double y = 9; y <= 135; y += 9) {
                    int half = AimTarget.pickHalf(x, 0);
                    double[] goal = AimTarget.goalInHalf(alliance, half, blueLeft, blueRight);
                    double outInches = (goal[0] - x) * -half;   // 在開口外面多遠；負的 = 在開口後面，射不進去
                    if (outInches < 1 || Math.hypot(goal[0] - x, goal[1] - y) < 24) continue;
                    for (double[] o : offsets) {
                        int left = 0, swaps = 0;
                        for (int step = 0; step < 1440; step++) {   // 每步 0.5°，晃動 ±0.7° 比一步大，才會真的來回
                            double rad = Math.toRadians(0.5 * step + 1.4 * (noise.nextDouble() - 0.5)), cos = Math.cos(rad), sin = Math.sin(rad);
                            double[] a = {x + o[0] * cos - o[1] * sin, y + o[0] * sin + o[1] * cos};
                            double[] b = {x + o[2] * cos - o[3] * sin, y + o[2] * sin + o[3] * cos};
                            int next = AimTarget.pickLeft(goal, a, b, left, AimConstants.kPairGapInches);
                            double[] aim = AimTarget.splitGoal(goal, a, b, next, AimConstants.kPairGapInches);
                            // * 線距小於一顆球時已經警告不要射，那裡幾乎是正側面，兩點看起來重疊，換邊不影響
                            if (left != 0 && next != left && aim[4] >= AimConstants.kBallInches) swaps++;
                            left = next;
                            double[] aimA = {aim[0], aim[1]}, aimB = {aim[2], aim[3]};
                            double offset = Math.max(Math.abs(aim[1] - goal[1]), Math.abs(aim[3] - goal[1])), across = outInches / Math.hypot(goal[0] - x, goal[1] - y);
                            cases++;
                            if (isLeftOf(a, aimA, b) != isLeftOf(a, aimA, aimB) && isLeftOf(b, aimB, a) != isLeftOf(b, aimB, aimA)) crossed++;
                            if (offset > AimConstants.kLineHalfInches + 1e-9) outside++;
                            // 用兩個瞄準點獨立算一次實際的線距，跟回報的比
                            if (Math.abs(aim[4] - Math.abs(aim[1] - aim[3]) * across) > 1e-6
                                    || aim[4] < AimConstants.kPairGapInches - 1e-6 && offset < AimConstants.kLineHalfInches - 1e-9) wrongGap++;
                            if (across > Math.cos(Math.toRadians(45))) frontGapInches = Math.min(frontGapInches, aim[4]);
                        }
                        extraSwaps += Math.max(0, swaps - 4);   // 轉兩圈剛好對調 4 次
                    }
                }
            }
        }
        check("雙砲台試了幾種位置與車頭方向", cases, "種", 100000, 1e9);
        check("兩條瞄準線交叉", crossed, "次", 0, 0);
        check("瞄到線的外面", outside, "次", 0, 0);
        check("線距太近或報錯", wrongGap, "次", 0, 0);
        check("能射的位置，左右來回跳", extraSwaps, "次", 0, 0);
        check("正面 45° 以內，兩條線最近", frontGapInches, "in", AimConstants.kBallInches, 99);
    }

    private static boolean isLeftOf(double[] from, double[] to, double[] point) {
        return (to[0] - from[0]) * (point[1] - from[1]) - (to[1] - from[1]) * (point[0] - from[0]) > 0;
    }

    /** 從網頁貼回來的兩行有沒有貼錯：少貼一行、格數不同，比賽時查表會當掉或查錯 */
    private static void checkFlywheelTable() {
        section("8. 飛輪的距離表", "FlywheelConstants 3-3 的兩個陣列");
        double[] dist = FlywheelConstants.kDistanceInches, rpm = FlywheelConstants.kRpm;
        check("距離與轉速的格數差", dist.length - rpm.length, "格", 0, 0);
        int wrong = 0;
        for (int i = 1; i < dist.length; i++) if (!(dist[i] > dist[i - 1])) wrong++;
        check("距離沒有由小到大", wrong, "處", 0, 0);
    }

    /** 每個 OpMode 都真的 INIT → START → STOP 一次：抓「一按就當掉」的程式，也確認車子會動、自動接手動位置不會跑掉 */
    /** 「寫進程式」：在三個常數檔的複本上改，確認每個都找得到、只改到該改的那一個（不會動到真的檔案） */
    private static void checkConstantsWriter(Path teamcode) {
        section("寫回 Constants：在複本上試寫", "名稱改過、檔案排版變了就會不通過");
        String main = "Swerve/Constants.java", pedro = "Swerve/pedro/PedroConstants.java", mech = "subsystem/SubsystemConstants.java";
        String[][] numbers = {{main, "ModuleConstants", "kServoFullSpeedPower"}, {main, "DriveConstants", "kDriveKsPower"},
                {main, "DriveConstants", "kDriveKvPowerPerMps"}, {main, "GyroConstants", "kPinpointXPodOffsetMm"},
                {main, "GyroConstants", "kPinpointYPodOffsetMm"}, {main, "AutoConstants", "kMaxAccelerationMetersPerSecondSquared"},
                {main, "AutoConstants", "kMaxDecelMetersPerSecondSquared"}, {main, "AutoConstants", "kPTranslation"},
                {main, "AutoConstants", "kPThetaController"}, {main, "AutoConstants", "kMaxLateralAccelMps2"},
                {main, "OIConstants", "kHeadingHoldP"}, {pedro, "pedro", "kTranslationP"}, {pedro, "pedro", "kHeadingP"},
                {pedro, "pedro", "kMaxSpeedInPerSec"}, {pedro, "pedro", "kNaturalDecelInPerSec2"},
                {pedro, "pedro", "kBrakeDelaySec"}, {pedro, "pedro", "kBrakeDecelInPerSec2"},
                {pedro, "pedro", "kTurnBrakeDelaySec"}, {pedro, "pedro", "kTurnBrakeDecelRadPerSec2"},
                {pedro, "pedro", "kHeadingDriveRatio"}, {pedro, "pedro", "kTranslationalDeviationToleranceIn"},
                {pedro, "pedro", "kHeadingDeviationToleranceDeg"},
                {mech, "FlywheelConstants", "kF"}, {mech, "FlywheelConstants", "kP"}, {mech, "TurretConstants", "kEncoderOffsetDeg"},
                {mech, "TurretConstants", "kMinAngleDeg"}, {mech, "TurretConstants", "kMaxAngleDeg"}, {mech, "TurretConstants", "kP"},
                {mech, "TurretConstants", "kD"}, {mech, "TurretConstants", "kF"}, {mech, "TurretConstants", "kV"}};
        List<ConstantsWriter.Edit> edits = new ArrayList<>();
        for (int i = 0; i < numbers.length; i++) {
            edits.add(new ConstantsWriter.Edit(numbers[i][0], numbers[i][1], numbers[i][2], (7000 + i) + ".5"));
        }
        String[] pods = {"kFrontLeftPod", "kFrontRightPod", "kBackLeftPod", "kBackRightPod"};
        for (int i = 0; i < 4; i++) {
            edits.add(new ConstantsWriter.Edit(main, "DriveConstants", pods[i], "new PidfGains(7.1, 7.2, 7.3)"));
            edits.add(new ConstantsWriter.Edit(main, "DriveConstants", pods[i], String.valueOf(!DriveConstants.kAllPods[i].driveMotorReversed)));
        }
        edits.add(new ConstantsWriter.Edit(pedro, "pedro", "kBrakeAtEnd", String.valueOf(!PedroConstants.kBrakeAtEnd)));
        edits.add(new ConstantsWriter.Edit(pedro, "pedro", "kCosineScale", String.valueOf(!PedroConstants.kCosineScale)));
        edits.add(new ConstantsWriter.Edit(mech, "FlywheelConstants", "kDistanceInches", "{7.0, 8.0}"));
        edits.add(new ConstantsWriter.Edit(mech, "FlywheelConstants", "kRpm", "{7.0, 9.0}"));
        edits.add(new ConstantsWriter.Edit(mech, "AimConstants", "kBlueLeftGoalInches", "{7.0, 10.5}"));
        edits.add(new ConstantsWriter.Edit(mech, "AimConstants", "kBlueRightGoalInches", "{7.0, 11.5}"));
        edits.add(new ConstantsWriter.Edit(mech, "AimConstants", "kPairGapInches", "7.25"));
        edits.add(new ConstantsWriter.Edit(main, "GyroConstants", "kControlHubLogoFacing", "RevHubOrientationOnRobot.LogoFacingDirection.TEST"));
        edits.add(new ConstantsWriter.Edit(main, "GyroConstants", "kControlHubUsbFacing", "RevHubOrientationOnRobot.UsbFacingDirection.TEST"));
        try {
            Path copy = Files.createTempDirectory("swerve-constants");
            int changedLines = 0;
            for (String file : new String[]{main, pedro, mech}) {
                Files.createDirectories(copy.resolve(file).getParent());
                Files.copy(teamcode.resolve(file), copy.resolve(file));
            }
            count("每個參數都找得到並寫入", ConstantsWriter.write(copy, edits).size() == edits.size());
            count("再寫一次不會有變化", ConstantsWriter.write(copy, edits).isEmpty());
            for (String file : new String[]{main, pedro, mech}) {
                List<String> before = Files.readAllLines(teamcode.resolve(file)), after = Files.readAllLines(copy.resolve(file));
                for (int i = 0; i < before.size(); i++) if (!before.get(i).equals(after.get(i))) changedLines++;
            }
            count("只動到要改的那幾行", changedLines == edits.size());
            String saved = Files.readString(copy.resolve(main));
            boolean refused = false;
            try {
                ConstantsWriter.write(copy, List.of(new ConstantsWriter.Edit(main, "AutoConstants", "kPTranslation", "1.0"),
                        new ConstantsWriter.Edit(main, "AutoConstants", "kNoSuchName", "1.0")));
            } catch (IllegalArgumentException e) {
                refused = saved.equals(Files.readString(copy.resolve(main)));
            }
            count("有一個找不到就全部不寫", refused);
        } catch (IOException | IllegalArgumentException e) {
            count("寫回 Constants：" + e.getMessage(), false);
        }
    }

    private static void checkDriverHub() {
        section("9. Driver Hub：TeamCode 裡每個 OpMode 都跑一次", "INIT → START → STOP，中間推左搖桿往前");
        RobotPhysics physics = new RobotPhysics();
        SimHardware hardware = new SimHardware(physics, 1);
        System.setProperty("sim.hubTunerPort", "0");   // 0 = 隨便一個空的 port，模擬器開著也能檢查
        DriverHub hub = new DriverHub(physics, hardware, SwerveDesktopSim.kTeleStart);
        count("選單裡有 Swerve_Tuner", hub.entries.stream().anyMatch(e -> e.name.equals("Swerve_Tuner")));
        check("找到的 OpMode", hub.entries.size(), "個", 1, 99);
        for (int i = 0; i < hub.entries.size(); i++) {
            DriverHub.Entry entry = hub.entries.get(i);
            hub.resetPlace();
            double movedCm = runOpMode(hub, physics, hardware, i, 2.0);
            count(entry.name + " 出錯", hub.error.isEmpty());
            print(pad(entry.name, 44) + (hub.error.isEmpty() ? "正常" : hub.error) + mark(hub.error.isEmpty()));
            if (entry.type == Swerve_TeleOp.class || entry.type == Swerve_PoseAuto.class || entry.type == Swerve_Autonomous.class) {
                check(entry.name + " 開了多遠", movedCm, "cm", entry.autonomous ? 30 : 200, 500);
            }
        }

        // * 自動停在半路，手動要從那裡接著開，不可以跳回起點
        hub.resetPlace();
        runOpMode(hub, physics, hardware, indexOf(hub, Swerve_PoseAuto.class), 2.0);
        double x = physics.x, y = physics.y;
        runOpMode(hub, physics, hardware, indexOf(hub, Swerve_TeleOp.class), 0.0);
        Pose2d seen = hub.getSeenPose();
        check("自動 → 手動，車子被搬動", 100 * Math.hypot(physics.x - x, physics.y - y), "cm", 0, 3);
        check("自動 → 手動，程式以為的位置差", 100 * Math.hypot(seen.getX() - physics.x, seen.getY() - physics.y), "cm", 0, 5);
    }

    private static int indexOf(DriverHub hub, Class<?> type) {
        for (int i = 0; i < hub.entries.size(); i++) if (hub.entries.get(i).type == type) return i;
        throw new IllegalStateException("選單裡沒有 " + type.getSimpleName());
    }

    /** INIT → 等準備好 → START 跑 runSec 秒 → STOP；回傳 START 之後離開原地最遠多少 (cm) */
    private static double runOpMode(DriverHub hub, RobotPhysics physics, SimHardware hardware, int index, double runSec) {
        Gamepad driver = new Gamepad(), operator = new Gamepad();
        hub.init(index);
        double giveUpSec = physics.tSec + 20.0;
        while (hub.isActive() && !hub.isReady() && physics.tSec < giveUpSec) stepHub(hub, hardware, driver, operator);
        double x = physics.x, y = physics.y, farCm = 0.0;
        if (hub.isReady()) hub.start();
        driver.left_stick_y = -1.0f;
        for (double end = physics.tSec + runSec; hub.isActive() && physics.tSec < end; ) {
            stepHub(hub, hardware, driver, operator);
            farCm = Math.max(farCm, 100 * Math.hypot(physics.x - x, physics.y - y));
        }
        hub.stop();
        while (hub.isActive() && physics.tSec < giveUpSec + runSec) stepHub(hub, hardware, driver, operator);
        if (hub.isActive()) throw new IllegalStateException(hub.entry.name + " 停不下來");
        return farCm;
    }

    private static void stepHub(DriverHub hub, SimHardware hardware, Gamepad driver, Gamepad operator) {
        hub.step(Rig.kLoopSec, driver, operator);
        hardware.advance(Rig.kLoopSec);
        if (hub.parked) return;
        // ! INIT 算路線、STOP 等車子停穩時，OpMode 不會跟模擬對時：照真實時間等它，模擬時間才不會一口氣衝過去
        try {
            Thread.sleep((long) (Rig.kLoopSec * 1000));
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    private static void checkTurretMove(double minDeg, double maxDeg, double fromDeg, double toDeg, double expectedDeg) {
        RobotPhysics physics = new RobotPhysics();
        SimHardware hardware = new SimHardware(physics, 1);
        OpObject host = new TurretRig.Host();
        host.hardwareMap = hardware;
        Turret turret = new Turret(null);
        host.RegisterBehavior(turret);
        physics.turretAngleRad = Math.toRadians(fromDeg);
        turret.Init();
        turret.setGains(1.6, 0.085, 0.05, 0.085);
        turret.setRange(TurretConstants.kEncoderOffsetDeg, minDeg, maxDeg);
        turret.Start();
        turret.turnToRobotAngle(toDeg);
        double low = fromDeg, high = fromDeg;
        while (physics.tSec < 3.0) {
            turret.Loop();
            hardware.advance(0.012);
            low = Math.min(low, Math.toDegrees(physics.turretAngleRad));
            high = Math.max(high, Math.toDegrees(physics.turretAngleRad));
        }
        String name = String.format(Locale.US, "%.0f° → %.0f°（%.0f ~ %.0f）", fromDeg, toDeg, minDeg, maxDeg);
        check(name + " 停在", Math.toDegrees(physics.turretAngleRad), "°", expectedDeg - 3, expectedDeg + 3);
        if (maxDeg - minDeg >= 360) return;
        check(name + " 超出兩端", Math.max(minDeg - low, high - maxDeg), "°", -999, 0);
    }

    /**
     * 示意的砲台：從轉軸沿著砲管畫一條線，離目標最近多少；車子停著、邊走邊轉都要對準
     * * 用「轉軸真正的位置」檢查：偏移量加錯邊、忘了跟著車頭轉，都會差好幾 cm
     */
    private static void checkTurretRig(double xInches, double yInches) {
        TurretRig rig = new TurretRig(xInches, yInches);
        LongSupplier clock = SwerveModule.nanoClock;
        double[] sec = {0.0};
        SwerveModule.nanoClock = () -> (long) (sec[0] * 1e9) + 1_000_000_000L;
        double still = 0.0, moving = 0.0;
        // * 目標在左前方，車子一邊往前走一邊左右轉（車頭 ±60°，最快約 90°/s）
        for (; sec[0] < 12.0; sec[0] += 0.012) {
            double run = Math.max(0.0, sec[0] - 2.0);
            double turnRad = Math.toRadians(60) * Math.sin(1.5 * run), omega = run > 0 ? Math.toRadians(90) * Math.cos(1.5 * run) : 0.0;
            double speed = run > 0 ? 0.1 : 0.0;
            Pose2d robot = new Pose2d(0.5 + speed * run, 0.5, turnRad);
            rig.aimAt(1.5, 2.0, robot, speed, 0.0, omega);
            rig.step(0.012);
            double x = DistanceUnit.INCH.toMeters(xInches), y = DistanceUnit.INCH.toMeters(yInches);
            double pivotX = robot.getX() + x * Math.cos(turnRad) - y * Math.sin(turnRad);
            double pivotY = robot.getY() + x * Math.sin(turnRad) + y * Math.cos(turnRad);
            double aimRad = turnRad + Math.toRadians(rig.getAngleDeg());
            double missCm = 100 * Math.abs((1.5 - pivotX) * Math.sin(aimRad) - (2.0 - pivotY) * Math.cos(aimRad));
            if (sec[0] > 1.5 && run == 0.0) still = Math.max(still, missCm);
            if (run > 1.0) moving = Math.max(moving, missCm);
        }
        // * 換一個目標：從停著的地方轉到對面 180°，差 3° 以內算到
        double startDeg = rig.getAngleDeg(), swingSec = 0.0;
        double toRad = Math.toRadians(startDeg > 0 ? startDeg - 180 : startDeg + 180);
        for (double t = 0.0; t < 1.5; t += 0.012, sec[0] += 0.012) {
            rig.aimAt(50 * Math.cos(toRad), 50 * Math.sin(toRad), new Pose2d(0, 0, 0), 0.0, 0.0, 0.0);
            rig.step(0.012);
            if (Math.abs(rig.getAngleDeg() - Math.toDegrees(toRad)) > 3) swingSec = t + 0.012;
        }
        SwerveModule.nanoClock = clock;
        String name = String.format(Locale.US, "示意砲台（前 %.1f、左 %.1f in）", xInches, yInches);
        check(name + " 停著瞄準偏", still, "cm", 0, 5);
        check(name + " 邊走邊轉偏", moving, "cm", 0, 12);
        check(name + " 轉 180° 花", swingSec, "s", 0, 0.5);
    }

    // =====================================================================
    // 10. 工具：判斷與印表
    // =====================================================================

    private static void section(String title, String note) {
        section = title.trim();
        print("");
        print("── " + title.trim() + (note.isEmpty() ? "" : "（" + note + "）"));
    }

    /** 判斷 min ≤ value ≤ max，印一行 */
    private static void check(String name, double value, String unit, double min, double max) {
        boolean ok = value >= min && value <= max;   // NaN 會是 false
        String range = min == max ? "= " + number(min) : min == 0 ? "≤ " + number(max) : number(min) + " ~ " + number(max);
        print(pad(name, 44) + padLeft(number(value), 9) + " " + pad(unit, 6) + pad("標準 " + range, 18) + mark(ok));
        count(name, ok);
    }

    private static void count(String name, boolean ok) {
        if (ok) {
            passed++;
            return;
        }
        failed++;
        failures.append("\n  - ").append(section).append("｜").append(name);
    }

    private static String mark(boolean ok) {
        return ok ? "  通過" : "  ✗ 不通過";
    }

    private static String number(double value) {
        if (value == Math.rint(value) && Math.abs(value) < 1e6) return String.format(Locale.US, "%.0f", value);
        return String.format(Locale.US, Math.abs(value) < 10 ? "%.2f" : "%.1f", value);
    }

    private static void print(String line) {
        System.out.println(line);
    }

    /** 補空白到指定寬度；中文字算 2 格 */
    private static String pad(String text, int width) {
        return text + spaces(width - displayWidth(text));
    }

    private static String padLeft(String text, int width) {
        return spaces(width - displayWidth(text)) + text;
    }

    private static String spaces(int count) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < count; i++) sb.append(' ');
        return sb.toString();
    }

    private static int displayWidth(String text) {
        int width = 0;
        for (int i = 0; i < text.length(); i++) width += text.charAt(i) >= 0x2E80 ? 2 : 1;
        return width;
    }

    /** 兩個角度差幾度 (0 ~ 180) */
    private static double degreesApart(double aRad, double bRad) {
        return Math.toDegrees(Math.abs(SwerveMath.angleWrapRad(aRad - bRad)));
    }

    private static Pose2d pose(double xMeters, double yMeters, double headingDeg) {
        return new Pose2d(xMeters, yMeters, Math.toRadians(headingDeg));
    }

    // =====================================================================
    // 11. 內部類別
    // =====================================================================

    // 10-1 假設條件（預設值跟 RobotPhysics 一樣）
    private static final class Conditions {
        double servoBreakaway = 0.07;
        double servoFullPower = 0.34;
        double loopSec = Rig.kLoopSec;
        double friction = 0.06;
        boolean hubCoasts = true;
    }

    // 10-2 一台模擬車：物理 + 假硬體 + 真正的控制程式
    private static final class Rig {
        static final double kLoopSec = SwerveDesktopSim.kLoopSec;

        final RobotPhysics physics = new RobotPhysics();
        final SimHardware hardware;
        final SwerveSubsystem swerve;
        final JoystickDrive drive;
        private final Conditions conditions;
        private final Random random;
        private double nextStickSec = 0, stickX, stickY, stickTurn;
        boolean pathCorrection = false;   // true = 跟 Swerve_PathTeleOp 一樣
        boolean pressA = false;   // true = 下一圈按 A 重設駕駛視角
        double driverForwardRad = 0;

        Rig() {
            this(new Conditions(), 0);
        }

        Rig(Conditions conditions, long seed) {
            this.conditions = conditions;
            random = new Random(seed + 99);
            Arrays.fill(physics.servoBreakaway, conditions.servoBreakaway);
            physics.servoFullPower = conditions.servoFullPower;
            physics.driveFrictionPower = conditions.friction;
            physics.driveStictionPower = conditions.friction * 4.0 / 3.0;
            physics.hubCoasts = conditions.hubCoasts;
            hardware = new SimHardware(physics, seed);
            swerve = new SwerveSubsystem(hardware);
            swerve.setVoltageCompensation(DriveConstants.kTeleOpVoltageCompensation);
            drive = new JoystickDrive();
            place(0, 0, 0);
        }

        void place(double x, double y, double headingDeg) {
            SwerveDesktopSim.placeRobot(physics, hardware, swerve, pose(x, y, headingDeg));
            drive.reset();
        }

        /** 過一圈：每圈時間有 ±10% 的變化，跟實車一樣 */
        void advance() {
            hardware.advance(conditions.loopSec * (0.9 + 0.2 * random.nextDouble()));
        }

        /** 手動開 sec 秒（至少一圈）：往前、往左、逆時針，範圍 -1 ~ 1，場地視角 */
        void tele(double sec, double forward, double left, double turn) {
            double end = physics.tSec + sec;
            do {
                if (physics.tSec >= nextStickSec) {
                    stickX = forward;
                    stickY = left;
                    stickTurn = turn;
                    nextStickSec = physics.tSec + kStickSec;
                }
                swerve.periodic();
                if (swerve.isPoseLost()) drive.resetHeadingHold();   // 跟 Swerve_TeleOp 一樣
                if (pressA) {   // 跟 Swerve_TeleOp 一樣：讀完感測器、算速度之前處理按鍵
                    SwerveMath.Pose2d now = swerve.getPose();
                    if (swerve.isHeadingBroken()) {
                        swerve.resetOdometry(new SwerveMath.Pose2d(now.getX(), now.getY(), driverForwardRad));
                    } else {
                        driverForwardRad = now.getHeading();
                        if (swerve.isPoseBroken()) swerve.resetOdometry(now);
                    }
                    drive.setDriverForward(driverForwardRad);
                    drive.reset();
                    pressA = false;
                }
                drive.update(stickX, stickY, stickTurn, true, swerve.getHeading(),
                        swerve.getVelXMps(), swerve.getVelYMps(), swerve.getVelOmegaRadPerSec());
                if (pathCorrection && !swerve.isPoseBroken()) {
                    drive.correctPath(swerve.getPose().getX(), swerve.getPose().getY(), swerve.getVelXMps(), swerve.getVelYMps());
                } else {
                    drive.resetPath();
                }
                swerve.drive(drive.vxMps, drive.vyMps, drive.omegaRadPerSec, true, drive.getControlDtSec());
                advance();
            } while (physics.tSec < end);
        }

        double speed() {
            return Math.hypot(physics.vx, physics.vy);
        }

        double totalPower() {
            double sum = 0;
            for (int i = 0; i < 4; i++) sum += Math.abs(hardware.getDrivePower(i)) + Math.abs(hardware.getTurnPower(i));
            return sum;
        }

        /** 程式選的目標角度（翻面之後） */
        double targetRad(int i) {
            return swerve.getModule(i).getAngleRad() + swerve.getModule(i).getAngleErrorRad();
        }

        double poseErrorCm() {
            return 100 * Math.hypot(swerve.getPose().getX() - physics.x, swerve.getPose().getY() - physics.y);
        }
    }
}
