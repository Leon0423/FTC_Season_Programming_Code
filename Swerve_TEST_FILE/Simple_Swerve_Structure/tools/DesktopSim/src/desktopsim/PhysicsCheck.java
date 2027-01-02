package desktopsim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.robot.config.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.config.RobotConfig.ShooterUnit;
import org.firstinspires.ftc.teamcode.Swerve_PedroAuto;
import org.firstinspires.ftc.teamcode.Swerve_CustomAuto;
import org.firstinspires.ftc.teamcode.Swerve_TeleOp;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.LiveTune;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.AutoShotConstants;
import org.firstinspires.ftc.teamcode.subsystem.ShotLog;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.AimConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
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
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import java.util.function.DoubleUnaryOperator;
import java.util.function.Function;
import java.util.function.LongSupplier;

import static org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.kShooters;

/**
 * 不開畫面的檢查：把真正的 Swerve 程式放進物理模型跑一遍，印出數值並判斷通過 / 不通過
 * ! 「標準」是照目前這份程式在模擬裡的表現加上餘裕訂的，用來抓「改壞了」，不是實車規格
 * ! 模型的數字（車重、摩擦、伺服）都是假設值：全部通過也還是要上實車確認
 */
public final class PhysicsCheck {

    // ! 要寫在所有欄位之前：常數一載入就固定了資料夾與車名，晚了記錄會寫到上一次的資料夾、越疊越多
    // ! 選車要直接寫檔：一呼叫 RobotConfig，它就已經照舊的選擇載入了
    static {
        File folder = newFolder();
        System.setProperty("sim.data", folder.getPath());
        try {
            Files.writeString(folder.toPath().resolve("robot.txt"), System.getProperty("sim.robot", "oneShooter"));
        } catch (IOException e) {
            throw new IllegalStateException(e);
        }
    }

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private static final int kSeeds = 10;
    private static final double kStickSec = 0.04;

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
        checkRobots();
        if (args.length > 0) checkConstantsWriter(Path.of(args[0], "..", "java", "org", "firstinspires", "ftc", "teamcode").normalize());
        try {
            checkDriverHub();
            checkAutoShooting();
            if (kShooters.size() == 2) checkPairShooting();
            checkPrograms();
            checkLiveTune();
            checkShotLog();
            checkShotTest();
        } catch (RuntimeException e) {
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
            check(name + " 收斂時間", turn.settleMs, "ms", 0, 490 + 2.35 * Math.abs(targetDeg));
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
        // ! 要換很多組亂數：壞讀數會不會剛好被當成真的是運氣，只跑一組看不出來
        double worstReadDeg = 0;
        for (int seed = 0; seed < 30; seed++) {
            Rig seam = new Rig(new Conditions(), seed);
            seam.hardware.encoderSeamDeg = 4;
            while (seam.physics.tSec < 6) {
                aim(seam, seam.physics.tSec * Math.PI, false);   // 每秒 180°
                for (int i = 0; i < 4; i++) {
                    worstReadDeg = Math.max(worstReadDeg,
                            degreesApart(seam.swerve.getModule(i).getAngleRad(), seam.physics.wheelAngleRad[i]));
                }
            }
        }
        check("經過編碼器接縫 30 組，讀到的角度最多差", worstReadDeg, "°", 0, 30);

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

        // 3-3-1 調參網頁在執行中換方向、換電壓範圍（不用重灌）
        section("   執行中換設定：伺服裝反的 FL", "Constants 的「轉向反轉」填錯時，換過來之後要轉到對的一邊");
        Rig live = new Rig();
        live.hardware.turnMountedBackwards[0] = true;
        SwerveModule fl = live.swerve.getModule(0);
        for (int k = 0; k < 100; k++) aim(live, Math.toRadians(90), false);
        check("還沒換：叫它轉 90°，實際", wrapDeg(live.physics.wheelAngleRad[0]), "°", -93, -87);
        fl.setServoReversed(!fl.isServoReversed());
        for (int k = 0; k < 100; k++) aim(live, Math.toRadians(90), false);
        check("換過來：叫它轉 90°，實際", wrapDeg(live.physics.wheelAngleRad[0]), "°", 87, 93);
        double before = fl.getRawAngleRad(), minVolts = fl.getAnalogMinVolts(), maxVolts = fl.getAnalogMaxVolts();
        fl.setAnalogRange(minVolts, maxVolts + 0.07);
        check("maxV 多填 0.07 V，原始角度少多少", Math.toDegrees(before - fl.getRawAngleRad()), "°",
                Math.toDegrees(before) * 0.07 / 3.3 - 1.5, Math.toDegrees(before) * 0.07 / 3.2 + 1.5);
    }

    /** 一次轉向的成績（四顆取最差） */
    private static final class Turn {
        double settleMs, overshootDeg, residualDeg, travelDeg, pushErrorDeg;
    }

    /** 從 fromDeg 轉到 targetDeg */
    private static Turn turnTo(Rig rig, double fromDeg, double targetDeg, boolean canFlip, double settleDeg) {
        // 3-4 先停在起始角度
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

    /** 四顆輪子都轉向 target */
    private static void aim(Rig rig, double target, boolean canFlip) {
        rig.swerve.periodic();
        for (int i = 0; i < 4; i++) {
            if (canFlip) rig.swerve.getModule(i).setDesiredPower(target, 0.05, false);
            else rig.swerve.getModule(i).runTurnOnly(target);
        }
        rig.advance();
    }

    private static double wrapDeg(double rad) {
        return Math.toDegrees(SwerveMath.angleWrapRad(rad));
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
    // 4. 底盤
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
            if (rig.physics.tSec < start + 0.6) {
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
    // 5. 定位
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
        double turn = Math.PI / 2 - h0;
        double dx = rig.physics.x - x0, dy = rig.physics.y - y0;
        double expectedX = 1 + dx * Math.cos(turn) - dy * Math.sin(turn), expectedY = 2 + dx * Math.sin(turn) + dy * Math.cos(turn);
        check("重設後再開 1 s，位置誤差",
                100 * Math.hypot(rig.swerve.getPose().getX() - expectedX, rig.swerve.getPose().getY() - expectedY), "cm", 0, 1);
        check("重設後再開 1 s，朝向誤差", degreesApart(rig.swerve.getHeading(), rig.physics.headingRad + turn), "°", 0, 1);

        // 5-9 調參網頁在執行中把裝反的里程輪換過來
        Rig flipped = new Rig();
        flipped.hardware.xPodReversed = true;
        flipped.swerve.setPodsReversed(isForward(GyroConstants.kPinpointXPodDirection), !isForward(GyroConstants.kPinpointYPodDirection));
        for (int round = 0; round < 2; round++) {
            double startX = flipped.swerve.getPose().getX(), trueX = flipped.physics.x;
            flipped.tele(0.8, 1, 0, 0);
            check(round == 0 ? "X 輪裝反、換過方向，往前量到的比例" : "Pinpoint 重開機之後，往前量到的比例",
                    (flipped.swerve.getPose().getX() - startX) / (flipped.physics.x - trueX), "倍", 0.95, 1.05);
            flipped.hardware.pinpointDead = true;
            flipped.tele(0.4, 0, 0, 0);
            flipped.hardware.pinpointDead = false;
            flipped.hardware.pinpointRebooted = true;
            flipped.tele(0.3, 0, 0, 0);
        }
    }

    /** 5-4 朝向改用 Control Hub IMU */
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

            // 5-4-3 換 Hub IMU 斷線：改用 Pinpoint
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

            // 5-4-5 Pedro：假 Pinpoint 沒有模擬 setPosition()，朝向只會停在 0 開始算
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
    // 6. 手動
    // =====================================================================

    private static void checkTeleOp() {
        section("4. 手動 JoystickDrive", "每項換 " + kSeeds + " 組亂數取最差；-1 代表一直沒達到");
        double[][] r = runs(PhysicsCheck::startUp);
        // * 模擬加了「加速時重量往後、往外跑」之後，有五項的標準放寬約 1 成，不是程式變差
        checkWorst("起步到 1 m/s", r, 0, "s", 0, 0.35);
        checkWorst("起步打滑", r, 1, "cm", 0, 4);

        r = runs(PhysicsCheck::forwardToLeft);
        checkWorst("全速前進 → 左，翹頭時間", r, 4, "s", 0, 0.08);   // 限制煞車力道前約 0.14
        checkWorst("全速前進 → 左，走到新方向", r, 0, "s", 0, 0.75);
        checkWorst("全速前進 → 左，四輪對準新方向", r, 3, "s", 0, 0.55);
        checkWorst("全速前進 → 左，舊方向多滑", r, 1, "m", 0, 0.75);
        // ! 甩偏的標準沒有過時：四顆轉向增益一樣時約 3°，超過 6° 是四顆 P 差太多、到位時間不同造成的
        checkWorst("全速前進 → 左，車頭被甩偏", r, 2, "°", 0, 6);

        r = runs(PhysicsCheck::startSideways);
        checkWorst("停著（輪子朝前）→ 左，到 1 m/s", r, 0, "s", 0, 0.45);
        checkWorst("停著（輪子朝前）→ 左，往前偏", r, 1, "cm", 0, 13);

        r = runs(PhysicsCheck::weave);
        checkWorst("全速、每 0.35 s 左右換 30°，車頭最多擺", r, 0, "°", 0, 11);

        r = runs(PhysicsCheck::slowShake);
        checkWorst("零點歪 3°、搖桿 15% 直推，輪子每秒轉動量", r, 0, "°", 0, 8);

        r = runs(PhysicsCheck::straightVersusSpin);
        checkWorst("直走 ÷ 原地轉，輪子轉速比", r, 0, "倍", 0.95, 1.05);
        checkWorst("全速直走，驅動功率", r, 1, "", 0.99, 1);

        r = runs(PhysicsCheck::forwardToBackLeft);
        checkWorst("全速前進 → 左後 120°，到 1.5 m/s", r, 0, "s", 0, 0.75);

        r = runs(rig -> flipEdge(rig, 0, 105, 0));
        checkWorst("停著 → 105°（翻面門檻），車頭被甩偏", r, 0, "°", 0, 7);
        r = runs(rig -> flipEdge(rig, 1, 150, 0));
        checkWorst("全速 → 150°（翻面門檻），車頭被甩偏", r, 0, "°", 0, 6);
        r = runs(rig -> flipEdge(rig, 1, 150, 2));
        checkWorst("鎖車頭、歪 2°，全速 → 150°，車頭被甩偏", r, 0, "°", 0, 6);
        r = runs(PhysicsCheck::holdThenRelease);
        checkWorst("鎖車頭、歪 3°，全速 → 放開，離鎖定方向", r, 0, "°", 0, 6);
        r = runs(PhysicsCheck::spinThenPush);
        checkWorst("自轉放開 0.1 s 就往前全推，車頭再轉", r, 0, "°", 0, 43);

        r = runs(PhysicsCheck::forwardToBack);
        checkWorst("全速前進 → 後退，翹頭時間", r, 3, "s", 0, 0);
        checkWorst("全速前進 → 後退，反向到 1.6 m/s", r, 0, "s", 0, 1.2);
        checkWorst("全速前進 → 後退，多衝出去", r, 1, "m", 0, 0.60);
        checkWorst("全速前進 → 後退，最低電壓", r, 2, "V", 8.0, 13);

        r = runs(PhysicsCheck::tunerCurrentLimit);
        checkWorst("調參限流：全速前進 → 後退，最低電壓", r, 0, "V", 11.0, 13);
        checkWorst("調參限流：前進 2 s 的車速", r, 1, "m/s", 1.6, 2.2);
        checkWorst("調參限流：後退 2.5 s 的車速", r, 2, "m/s", -2.2, -1.6);

        r = runs(PhysicsCheck::halfStick);
        checkWorst("全速 → 收半油，降到 1.2 m/s", r, 0, "s", 0, 0.35);
        checkWorst("全速 → 收半油，0.5 s 後車速", r, 1, "m/s", 0.6, 1.2);

        r = runs(PhysicsCheck::releaseStick);
        checkWorst("全速 → 放開，翹頭時間", r, 5, "s", 0, 0);
        checkWorst("全速 → 放開，停下來", r, 0, "s", 0, 0.85);
        checkWorst("全速 → 放開，滑行", r, 1, "m", 0, 0.66);
        checkWorst("全速 → 放開，往旁邊偏", r, 2, "cm", 0, 2);
        checkWorst("全速 → 放開，車頭被甩偏", r, 3, "°", 0, 4.5);
        checkWorst("全速 → 放開，煞車途中最大逆轉功率（0 = 不逆轉馬達）", r, 4, "", 0, 0);

        r = runs(PhysicsCheck::releaseTurn);
        checkWorst("全速旋轉 → 放開（鎖車頭），停轉", r, 0, "s", 0, 0.80);
        checkWorst("全速旋轉 → 放開，停好後又彈回", r, 1, "°", 0, 4);

        r = runs(PhysicsCheck::reverseTurn);
        checkWorst("旋轉反打，反向到 6 rad/s", r, 0, "s", 0, 1.0);
        checkWorst("旋轉反打，最低電壓", r, 1, "V", 8.0, 13);

        r = runs(PhysicsCheck::driveWhileTurning);
        checkWorst("直推 + 旋轉 2 s，路線偏向", r, 0, "°", 0, 5);
        checkWorst("直推 + 旋轉 2 s，旋轉速度", r, 1, "rad/s", 3, 12);

        r = runs(rig -> weakServo(rig, new double[]{0.219, 0.219, 0.219, 0.219}));
        checkWorst("一顆伺服較弱，四顆共用平均（對照），那顆差", r, 0, "°", 2, 20);
        double sharedDeg = Arrays.stream(r).mapToDouble(v -> v[0]).max().getAsDouble();
        r = runs(rig -> weakServo(rig, new double[]{0.205, 0.205, 0.205, 0.26}));
        checkWorst("一顆伺服較弱，每顆各量各的，那顆差", r, 0, "°", 0, 0.8 * sharedDeg);

        r = runs(PhysicsCheck::driveWhileTurningSlowLoop);
        checkWorst("直推 + 旋轉全推，一圈 20 ms，路線偏向", r, 0, "°", 0, 8);
        for (double turn : new double[]{0.4, 0.8, 1.0}) {
            Rig both = new Rig();
            both.tele(0.6, 1, 0, turn);
            double x0 = both.physics.x, y0 = both.physics.y, h0 = both.physics.headingRad;
            both.tele(1.5, 1, 0, turn);
            check(String.format("平移全推 + 旋轉 %.1f，平均車速", turn),
                    Math.hypot(both.physics.x - x0, both.physics.y - y0) / 1.5, "m/s", 1.1, 2.1);
            check(String.format("平移全推 + 旋轉 %.1f，旋轉速度", turn), (both.physics.headingRad - h0) / 1.5, "rad/s", 2, 12);
        }

        r = runs(PhysicsCheck::holdWhenPinpointDies);
        checkWorst("鎖車頭、歪 25° 時斷線，放開 5 s 自轉", r, 0, "°", 0, 15);

        r = runs(PhysicsCheck::stickCircle);
        checkWorst("搖桿畫圓（每秒半圈），方向落後", r, 0, "°", 0, 30);
        checkWorst("搖桿畫圓，平均車速", r, 1, "m/s", 1.2, 2.1);

        r = runs(rig -> offsetsCrooked(rig, 5));
        checkWorst("四顆零點都歪 5°，全速直推偏向", r, 0, "°", 0, 8);
        r = runs(rig -> offsetsCrooked(rig, 15));
        checkWorst("四顆零點都歪 15°，全速直推偏向", r, 0, "°", 0, 18);

        r = runs(PhysicsCheck::podsReversed);
        checkWorst("Pinpoint 兩個方向都填反，手動極速", r, 0, "m/s", 1.8, 2.2);

        r = runs(PhysicsCheck::podsUnplugged);
        checkWorst("里程輪線掉了，手動極速", r, 0, "m/s", 1.8, 2.2);

        r = runs(PhysicsCheck::resetViewWhileDriving);
        checkWorst("行駛中重設視角（差 180°），最低電壓", r, 0, "V", 8.0, 13);
        checkWorst("行駛中重設視角（差 180°），打滑", r, 1, "cm", 0, 6);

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

        r = runs(PhysicsCheck::jammedPodSlowLoop);
        checkWorst("轉向卡死、一圈 115 ms，有回報卡住", r, 0, "", 1, 1);
        checkWorst("轉向卡死、一圈 115 ms，出力時間比例", r, 1, "", 0, 0.75);

        r = runs(PhysicsCheck::pushWall);
        checkWorst("頂牆 1 s，平均推力", r, 0, "N", 40, 130);
        checkWorst("頂牆後放開反向，1 s 後離牆", r, 1, "m", 0.6, 3);

        section("   手動 + 路線修正 correctPath", "全速直推 2 s（約 3.4 m）後往旁邊偏多少");
        r = runs(rig -> pathDrift(rig, false, 5, 0));
        checkWorst("四顆零點歪 5°，沒開（對照）", r, 0, "cm", 20, 40);
        r = runs(rig -> pathDrift(rig, true, 5, 0));
        checkWorst("四顆零點歪 5°，有開", r, 0, "cm", 0, 8);
        r = runs(rig -> pathDrift(rig, true, 15, 0));
        checkWorst("四顆零點歪 15°，有開", r, 0, "cm", 0, 28);
        r = runs(rig -> pathDrift(rig, true, 0, 0.5));
        checkWorst("邊走邊轉，有開", r, 0, "cm", 0, 5.5);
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
        r = runs(rig -> {
            rig.pathCorrection = true;
            return forwardToLeft(rig);
        });
        checkWorst("有開，全速前進 → 左，走到新方向", r, 0, "s", 0, 0.75);
        checkWorst("有開，全速前進 → 左，舊方向多滑", r, 1, "m", 0, 0.7);   // 理由同上面沒開的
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
    /** 限流後電壓不能掉太低，但還是要跑得到最高速、煞得住 */
    private static double[] tunerCurrentLimit(Rig rig) {
        rig.swerve.setMaxPushPower(0.4);
        rig.swerve.setVoltageCompensation(true);
        rig.tele(2.0, 1, 0, 0);
        double forwardMps = rig.physics.vx;
        rig.tele(2.5, -1, 0, 0);
        return new double[]{rig.physics.minBatteryVolts, forwardMps, rig.physics.vx};
    }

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

    /** 零點沒對準時車頭會慢慢歪，鎖車頭修正時四顆輪子不可以左右來回抖 */
    private static double[] slowShake(Rig rig) {
        rig.hardware.offsetErrorDeg[0] = 3;
        rig.hardware.offsetErrorDeg[3] = -2;
        rig.tele(1, 0.15, 0, 0);
        double start = rig.physics.tSec, turnedDeg = 0;
        while (rig.physics.tSec < start + 3) {
            double[] before = rig.physics.wheelAngleRad.clone();
            rig.tele(0.001, 0.15, 0, 0);
            for (int i = 0; i < 4; i++) turnedDeg += Math.toDegrees(Math.abs(rig.physics.wheelAngleRad[i] - before[i])) / 4;
        }
        return new double[]{turnedDeg / 3};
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
        rig.physics.resetPeaks();
        double start = rig.physics.tSec, startX = rig.physics.x, startHeading = rig.physics.headingRad, reach = -1, bent = 0, aimed = 0;
        while (rig.physics.tSec < start + 1.5) {
            rig.tele(0.001, 0, 1, 0);
            for (int i = 0; i < 4; i++) {
                double offRad = rig.physics.headingRad + rig.physics.wheelAngleRad[i] - Math.PI / 2;
                if (Math.abs(Math.sin(offRad)) > Math.sin(Math.toRadians(8))) aimed = rig.physics.tSec - start;
            }
            bent = Math.max(bent, degreesApart(rig.physics.headingRad, startHeading));
            if (reach < 0 && rig.physics.vy > 1.6 && Math.abs(rig.physics.vx) < 0.2) reach = rig.physics.tSec - start;
        }
        return new double[]{reach, rig.physics.x - startX, bent, aimed, rig.physics.tipSec};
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

    /** 先往前（速度 0 = 停著），再推到指定方向 → 車頭最多被甩幾度 */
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
        return new double[]{reach, farthest, rig.physics.minBatteryVolts, rig.physics.tipSec};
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

    /** 斜向全速→ 放開 */
    private static double[] releaseStick(Rig rig) {
        rig.tele(1.8, 0.6, 0.8, 0);
        rig.physics.resetPeaks();
        double start = rig.physics.tSec, startX = rig.physics.x, stop = -1;
        double startY = rig.physics.y, startHeading = rig.physics.headingRad, power = 0;
        while (rig.physics.tSec < start + 1.5) {
            rig.tele(0.001, 0, 0, 0);
            if (stop < 0 && rig.speed() < 0.05) stop = rig.physics.tSec - start;
            if (rig.physics.tSec < start + 2 * kStickSec) continue;   // 手把還沒把「放開」送到
            if (rig.speed() < 0.5) continue;
            for (int i = 0; i < 4; i++) power = Math.max(power, -rig.hardware.getDrivePower(i) * Math.signum(rig.physics.wheelMps[i]));
        }
        double dx = rig.physics.x - startX, dy = rig.physics.y - startY;
        return new double[]{stop, 0.6 * dx + 0.8 * dy, 100 * Math.abs(0.6 * dy - 0.8 * dx),
                degreesApart(rig.physics.headingRad, startHeading), power, rig.physics.tipSec};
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
        if (!rig.drive.isHeadingHoldEnabled()) rig.drive.toggleHeadingHold();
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

    /** 右後輪的伺服比較弱，直推 + 旋轉 2 s → {那顆輪子跟目標平均差幾度} */
    private static double[] weakServo(Rig rig, double[] halfSpeedPower) {
        rig.physics.servoFullPower[3] = 0.45;
        for (int i = 0; i < 4; i++) rig.swerve.getModule(i).setTurnHalfSpeedPower(halfSpeedPower[i]);
        rig.tele(0.5, 1, 0, 0);
        double end = rig.physics.tSec + 2, sum = 0;
        int count = 0;
        while (rig.physics.tSec < end) {
            rig.tele(0.001, 1, 0, 0.6);
            sum += Math.abs(Math.toDegrees(rig.swerve.getModule(3).getAngleErrorRad()));
            count++;
        }
        return new double[]{sum / count};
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
    // 7. 自動
    // =====================================================================

    // 7-1 每條路線都要符合的標準
    private static final boolean kKsMeasured = DriveConstants.kDriveKsPower > 0.0;
    private static final double kMaxErrorDeg = kKsMeasured ? 2.5 : 8.0;
    private static final double kMaxOvershootCm = 1.0, kMaxErrorCm = 2.0;
    private static final double kMaxLateralCm = 3.5, kMaxTrackDeg = 12, kMaxAccel = 3.2, kMaxDecel = 4.5;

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

        check("繞一圈：第一段真的有跑完", runRoute(new Rig(), route("lap"), "", 0).sec, "s", 3, 9);
        check("車頭突然跳 180° 的寫法，INIT 會報錯", rejects(g -> new PathBuilder(0, 0, 0, g)
                .line(24, 0).passThrough().line(60, 0).tangentReversed()) ? 1 : 0, "", 1, 1);
        check("tangent 接 tangent 不會誤報", rejects(g -> new PathBuilder(0, 0, 0, g)
                .line(24, 0).tangent().passThrough().line(48, 24).tangent()) ? 1 : 0, "", 0, 0);

        String drawnText = "start 24 16 0\nline 48 16\nspeed 1.2\npassThrough 0.8\nthen 0\n"
                + "curve 72 16 72 40\nheading 90\nthen 0.5\nturn 0\nspline 60 60 36 50 24 40\nheadingAt 0.2 45 0.6 0\n"
                + "arc 36 28 48 40\nfacePoint 36 40";
        PathBuilder drawn = SwerveDesktopSim.drawnRoute(drawnText, AutoGains.defaults());
        PathBuilder written = new PathBuilder(24, 16, 0, AutoGains.defaults())
                .line(48, 16).speed(1.2).passThrough(0.8).curve(new double[][]{{72, 16}}, 72, 40).heading(90).turn(0)
                .spline(new double[][]{{60, 60}, {36, 50}}, 24, 40).headingAt(new double[][]{{0.2, 45}, {0.6, 0}})
                .arc(36, 28, 48, 40).facePoint(36, 40);
        check("畫路線的文字跟手寫的 PathBuilder 是同一條", samePath(drawn, written) ? 1 : 0, "", 1, 1);
        List<List<double[]>> shapes = SwerveDesktopSim.shapePoints(drawnText, AutoGains.defaults());
        double gapInches = shapes.size() == 5 && shapes.get(2).isEmpty() ? 0 : 999;
        double[] end = {24, 16};
        for (List<double[]> points : shapes) {
            if (points.isEmpty()) continue;
            gapInches = Math.max(gapInches, Math.hypot(points.get(0)[0] - end[0], points.get(0)[1] - end[1]));
            end = points.get(points.size() - 1);
        }
        check("畫路線每一段的點頭尾相接，差最多", gapInches, "in", 0, 0.01);
        double[] expectedDeg = {0, 90, 0, 0, 180};
        List<Double> headings = SwerveDesktopSim.endHeadingsDeg(drawnText, AutoGains.defaults());
        double worstDeg = headings.size() == expectedDeg.length ? 0 : 999;
        for (int i = 0; i < expectedDeg.length && worstDeg < 999; i++) {
            double errorRad = SwerveMath.angleWrapRad(Math.toRadians(headings.get(i) - expectedDeg[i]));
            worstDeg = Math.max(worstDeg, Math.abs(Math.toDegrees(errorRad)));
        }
        check("畫路線每一段走完時的車頭，差最多", worstDeg, "°", 0, 0.5);
        java.util.function.LongSupplier clock = SwerveModule.nanoClock;
        List<double[]> film = new ArrayList<>();
        SwerveDesktopSim.AutoRun filmed = SwerveDesktopSim.driveDrawn(drawnText, film, AutoGains.defaults(), Alliance.BLUE);
        double[] first = film.get(0), last = film.get(film.size() - 1);
        check("畫路線的動畫：跑完，時鐘還回去", filmed.state == SwerveDesktopSim.AutoRun.State.DONE
                && SwerveModule.nanoClock == clock ? 1 : 0, "", 1, 1);
        check("畫路線的動畫：開頭離起點", Math.hypot(first[0] - 24, first[1] - 16), "in", 0, 0.1);
        check("畫路線的動畫：結尾離終點", Math.hypot(last[0] - 48, last[1] - 40), "in", 0, 1);
        checkFilmTurret("畫路線的動畫", last);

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
        SwerveDesktopSim.Route thenTurn = new SwerveDesktopSim.Route("", "", g -> new PathBuilder(0, 0, 0, g).line(60, 0).turn(90));
        Rig blocked = new Rig();
        Outcome turned = runRoute(blocked, thenTurn, "block", forever.sec - 0.6);
        check("被擋住放棄後原地轉：又開走多遠", turned.afterDeadCm, "cm", 0, 10);
        check("被擋住放棄後原地轉：朝向誤差", degreesApart(blocked.physics.headingRad, Math.PI / 2), "°", 0, kMaxErrorDeg);

        Outcome dead = runRoute(new Rig(), line, "dead", 0);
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

    /** 跑完一條路線 */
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
            if (result != PathFollower.Result.PASSED) {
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

    /** 7-3 Pedro 自動：跑 Swerve_PedroAuto 用的同一份 PedroConstants */
    private static void checkPedro() {
        section("   Pedro 自動", "全速，車頭固定朝前；離線 = 幾組亂數的平均");
        com.pedropathing.math.Pose start = com.pedropathing.math.Pose.zero();
        checkPedroPath("斜 22° 直線 59 in", com.pedropathing.api.Paths.line(start,
                new com.pedropathing.math.Pose(55, 22, 0)).constant(0), 3.0);
        checkPedroPath("左彎 90°", com.pedropathing.api.Paths.curve(start, new com.pedropathing.math.Pose(36, 0, 0),
                new com.pedropathing.math.Pose(36, 36, 0)).constant(0), 1.8);
        checkPedroPath("急彎", com.pedropathing.api.Paths.curve(start, new com.pedropathing.math.Pose(60, 0, 0),
                new com.pedropathing.math.Pose(0, 30, 0)).constant(0), 2.0);   // 沒有照彎度減速時是 4.9
        checkDrawnPedro();
        checkPedroBraking();
        checkPedroShake();
    }

    /** 走長直線時，四顆輪子不可以左右來回抖 */
    private static void checkPedroShake() {
        final double loopSec = 0.012;
        double turnedDeg = 0.0, movingSec = 0.0;
        for (int seed = 0; seed < 6; seed++) {
            RobotPhysics physics = new RobotPhysics();
            SimHardware hardware = new SimHardware(physics, seed);
            com.pedropathing.follower.Follower follower = PedroConstants.create(hardware);
            follower.follow(com.pedropathing.api.Paths.line(com.pedropathing.math.Pose.zero(),
                    new com.pedropathing.math.Pose(120, 10, 0)).constant(0));
            while (physics.tSec < 4.0 && DistanceUnit.METER.toInches(physics.x) < 108) {
                double[] before = physics.wheelAngleRad.clone();
                follower.update(loopSec);
                hardware.advance(loopSec);
                if (physics.vx < 0.8) continue;   // 單位 m/s，只看跑起來的時候
                movingSec += loopSec;
                for (int i = 0; i < 4; i++) turnedDeg += Math.toDegrees(Math.abs(physics.wheelAngleRad[i] - before[i])) / 4;
            }
        }
        check("長直線 120 in，每顆輪子每秒轉動量", turnedDeg / movingSec, "°", 0, 60);

        double backDeg = 0.0, endErrorDeg = 0.0;
        for (int seed = 0; seed < 6; seed++) {
            RobotPhysics physics = new RobotPhysics();
            physics.place(DistanceUnit.INCH.toMeters(10.5), DistanceUnit.INCH.toMeters(47.5), Math.PI);
            SimHardware hardware = new SimHardware(physics, seed);
            hardware.resync();
            com.pedropathing.follower.Follower follower = PedroConstants.create(hardware);
            for (int i = 0; i < 5; i++) {   // 先靜止幾圈，讓感測器讀到位置
                follower.update(loopSec);
                hardware.advance(loopSec);
            }
            double startSec = physics.tSec;
            follower.follow(com.pedropathing.api.Paths.curve(new com.pedropathing.math.Pose(10.5, 47.5),
                    new com.pedropathing.math.Pose(49.5, 25.5), new com.pedropathing.math.Pose(96, 26.5))
                    .linear(Math.PI, -Math.PI / 2));
            while (physics.tSec - startSec < 5.0) {
                follower.update(loopSec);
                hardware.advance(loopSec);
                if (DistanceUnit.METER.toInches(physics.x) < 80) backDeg = Math.max(backDeg, -Math.toDegrees(physics.omega));
            }
            endErrorDeg = Math.max(endErrorDeg, Math.abs(Math.toDegrees(
                    Math.IEEEremainder(physics.headingRad + Math.PI / 2, 2 * Math.PI))));
        }
        check("長彎邊走邊轉 90°，途中車頭往回擺最快", backDeg, "°/s", 0, 25);
        check("長彎邊走邊轉 90°，停下來車頭差", endErrorDeg, "°", 0, 2.5);
    }

    /** 終點前煞車：輪子要留在行進方向，不可以轉到側面橫著刮地、把車頭甩歪 */
    private static void checkPedroBraking() {
        final double loopSec = 0.012;
        double worstSideDeg = 0.0, worstTurnDeg = 0.0;
        for (int seed = 0; seed < 6; seed++) {
            RobotPhysics physics = new RobotPhysics();
            SimHardware hardware = new SimHardware(physics, seed);
            com.pedropathing.follower.Follower follower = PedroConstants.create(hardware);
            follower.follow(com.pedropathing.api.Paths.line(com.pedropathing.math.Pose.zero(),
                    new com.pedropathing.math.Pose(44, 0.5, 0)).constant(0));
            while (physics.tSec < 2.5) {
                follower.update(loopSec);
                hardware.advance(loopSec);
                worstTurnDeg = Math.max(worstTurnDeg, Math.abs(Math.toDegrees(physics.headingRad)));
                if (physics.vx < 0.4) continue;   // 單位 m/s，慢下來後小幅修正可以轉輪子
                for (double wheelRad : physics.wheelAngleRad) {
                    worstSideDeg = Math.max(worstSideDeg, Math.toDegrees(Math.asin(Math.abs(Math.sin(wheelRad)))));
                }
            }
        }
        check("直線煞車，輪子最多偏離前進方向", worstSideDeg, "°", 0, 25);
        check("直線煞車，車頭最多被甩歪", worstTurnDeg, "°", 0, 3.5);
    }

    /** 動畫的最後一點：車子停好後，砲管（加上球被車速帶走的距離）要朝著左半場籃框的瞄準點，長度 = 到開口的距離 */
    private static void checkFilmTurret(String name, double[] row) {
        double headRad = Math.toRadians(row[2]), aimRad = headRad + Math.toRadians(row[14]), farInches = row[16] / 2.54;
        double fromX = row[0] + row[12] * Math.cos(headRad) - row[13] * Math.sin(headRad) + row[17];
        double fromY = row[1] + row[12] * Math.sin(headRad) + row[13] * Math.cos(headRad) + row[18];
        double[] point = AimTarget.openingInHalf(Alliance.BLUE, -1);
        double wantRad = Math.atan2(point[1] - fromY, point[0] - fromX), wantInches = Math.hypot(point[0] - fromX, point[1] - fromY);
        check(name + "：砲台最後指的地方離瞄準點", Math.hypot(farInches * Math.cos(aimRad) - wantInches * Math.cos(wantRad),
                farInches * Math.sin(aimRad) - wantInches * Math.sin(wantRad)), "in", 0, 3);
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
        PedroRoute.withParams(params, algorithm -> new PedroRoute(text).drive(algorithm, Alliance.BLUE, 0.012, 2, 60));
        check("畫的路線用 Pedro 跑完，設定與時鐘都還原", SwerveModule.nanoClock == clock
                && config.maxAchievableForwardVelocity.get() == PedroConstants.kMaxSpeedInPerSec
                && config.naturalForwardDeceleration.get() == decelBefore
                && config.quadraticBrakeCoefficients.get().get(0, 0) == brakeBefore
                && config.brakeAtEnd.get() == PedroConstants.kBrakeAtEnd ? 1 : 0, "", 1, 1);

        PedroRoute[] route = new PedroRoute[1];
        PedroRoute.Run run = PedroRoute.withParams(new PedroRoute.Params(), algorithm ->
                (route[0] = new PedroRoute(text)).drive(algorithm, Alliance.BLUE, 0.012, 2, 60));
        double[] first = run.points.get(0);
        check("畫的路線：每一段都到點", run.finished && run.timeouts == 0 ? 1 : 0, "", 1, 1);
        check("畫的路線：不停車的兩段合成一個 addStep()", route[0].steps.size(), "個", 3, 3);
        check("畫的路線：開頭離起點", Math.hypot(first[0] - 24, first[1] - 16), "in", 0, 0.1);
        check("畫的路線：每段終點最多差", run.errorCm, "cm", 0, 3);
        checkFilmTurret("畫的路線", run.points.get(run.points.size() - 1));
        double[] headsDeg = {0, 90, 0, 90};
        double worstDeg = 0;
        for (int i = 0; i < headsDeg.length; i++) {
            worstDeg = Math.max(worstDeg, degreesApart(Math.toRadians(route[0].headsDeg.get(i)), Math.toRadians(headsDeg[i])));
        }
        check("畫的路線：每段走完時的車頭，差最多", worstDeg, "°", 0, 0.5);

        PedroRoute.Params weak = new PedroRoute.Params();
        weak.translationP = 0.1;
        check("畫的路線：平移 P 只有 0.1，逾時", PedroRoute.withParams(weak, algorithm ->
                new PedroRoute("start 24 16 0\nline 48 16\nheading 90\nline 60 16").drive(algorithm, Alliance.BLUE, 0.012, 2, 60)).timeouts, "段", 0, 0);

        PedroRoute.Run slow = PedroRoute.withParams(new PedroRoute.Params(), algorithm ->
                new PedroRoute("start 10 20 0\nline 130 20\nspeed 0.8").drive(algorithm, Alliance.BLUE, 0.012, 2, 60));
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

        Rig rig = new Rig();
        AutoGains gains = AutoGains.defaults();
        PathBuilder builder = new PathBuilder(0, 0, 0, gains).line(1.5, 0);
        SwerveDesktopSim.placeRobot(rig.physics, rig.hardware, rig.swerve, builder.getStartPose());
        rig.physics.wheelAngleRad[0] += Math.toRadians(25);
        rig.physics.servoJammed[0] = true;
        for (int i = 0; i < 5; i++) {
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
        checkTurretMove(-115, 95, 90, -110, -110);
        checkTurretMove(-115, 95, -110, 90, 90);
        checkTurretMove(-115, 95, 0, 130, 92);
        checkTurretMove(-115, 95, 0, -150, -112);
        checkTurretMove(-40, 200, 0, -170, 190);
        checkTurretMove(-175, 175, 170, -170, -170);
        checkTurretMove(-175, 175, -170, 170, 170);
        checkTurretMove(-175, 175, 5, 180, 172);
        checkTurretMove(-180, 180, 90, -110, 250);
        checkTurretCable();
        checkTurretTurns();
        checkServoTurret();
        checkTurretStill("沒有 F", 1.146, 0, 0, TurretConstants.kReadyToleranceDeg);
        checkTurretStill("模擬器的增益", 1.2, 0.06, 0.035, 1.6);
        if (TurretConstants.kType == TurretConstants.Type.CR) {
            for (double startPower : new double[]{0.03, 0.06, 0.10}) {   // 伺服起動功率：很鬆、模擬的、很緊
                checkTurretStill("車上的增益，起動功率 " + startPower, TurretConstants.kP, TurretConstants.kD, TurretConstants.kF, TurretConstants.kReadyToleranceDeg, startPower);
            }
        }
        for (TurretConfig config : new TurretConfig[]{kCrTurret, kServoTurret}) {
            checkTurretRig(config, -1.5, 0.0);
            checkTurretRig(config, 3.5, 0.0);
            checkTurretRig(config, -3.5, 0.0);
            checkTurretRig(config, 5.0, -6.0);
        }
        checkGoalSwitch();
        checkOpeningCenter();
        checkTurretOffset();
        checkPairAim();
        checkTwoTurrets();
    }

    private static final TurretConfig kCrTurret = new TurretConfig("turn", "turnEncoder", -1.5, 0.0, -1.0, 1.0, 0.0, -180.0, 180.0);
    private static final TurretConfig kServoTurret = new TurretConfig("turn", -1.5, 0.0, -1.0, 0.87);

    /** 瞄準點就是開口的截面積中心；左右容許角度跟一條一條掃的結果比 */
    private static void checkOpeningCenter() {
        double[] left = AimTarget.openingInHalf(Alliance.BLUE, -1);
        double area = 0, moment = 0, toleranceError = 0;
        for (double in = -2.795; in < 4.2; in += 0.01) {
            double wide = in <= 1.0 ? 20 : 20 * (4.2 - in) / 3.2;
            area += wide;
            moment += wide * in;
        }
        for (double x = 8; x <= 46; x += 2) {
            for (double y = 8; y <= 136; y += 0.5) {
                double low = 9, high = -9, face = Math.atan2(59 - y, 55.5 - x), far = Math.hypot(55.5 - x, 59 - y);
                for (double in = -2.8; in <= 4.2001; in += 0.1) {
                    double half = in <= 1.0 ? 10 : 10 * (4.2 - in) / 3.2;
                    for (double side : new double[]{-half, half}) {
                        double rad = SwerveMath.angleWrapRad(Math.atan2(59 + side - y, 55.5 + in - x) - face);
                        low = Math.min(low, rad);
                        high = Math.max(high, rad);
                    }
                }
                double free = Math.max(0, Math.min(-low, high) - Math.asin(AimConstants.kBallInches / 2 / far));
                toleranceError = Math.max(toleranceError, Math.abs(Math.toRadians(AimTarget.openingToleranceDeg(left, left, x, y)) - free));
            }
        }
        check("瞄準點離開口截面積中心", Math.abs(moment / area), "in", 0, 0.05);
        check("左右容許：跟掃出來的差", Math.toDegrees(toleranceError), "°", 0, 0.2);
        check("正面 60 in，左右容許", AimTarget.openingToleranceDeg(left, left, -4.5, 59), "°", 7, 9);
        check("正側面 60 in，左右容許", AimTarget.openingToleranceDeg(left, left, 55.5, -1), "°", 0.5, 2);
        count("車子在開口裡面不會當掉", AimTarget.openingToleranceDeg(left, left, 55.5, 59) == 0);
        AimTarget oneTurret = new AimTarget((SwerveSubsystem) null, Alliance.BLUE);
        oneTurret.addTurret(TurretConstants.kTurrets[0]);
        // 雙點偏離中心 2.7 in：正面 60 in 時 atan((10 − 2.7) / 60) − asin(1.8 / 60) ≈ 5.6°
        check("雙點，正面 60 in，左右容許", AimTarget.openingToleranceDeg(left, new double[]{55.5, 61.7}, -4.5, 59), "°", 5.3, 5.9);
        AimTarget.RobotState side = new AimTarget.RobotState(20, 20, Math.toRadians(90));
        double[] sidePivot = side.pivot(TurretConstants.kTurrets[0]);
        count("容許角度從砲台轉軸算，不是車子中心", oneTurret.getOpeningToleranceDeg(side) == AimTarget.openingToleranceDeg(left, left, sidePivot[0], sidePivot[1]));
    }

    /** 車上真正的 AimTarget：轉軸偏移從車子中心算起，車頭轉到哪個方向都要瞄得中 */
    private static void checkTurretOffset() {
        double worst = 0, distanceError = 0;
        for (double deg = -180; deg < 180; deg += 30) {
            RobotPhysics physics = new RobotPhysics();
            SimHardware hardware = new SimHardware(physics, 0);
            SwerveSubsystem swerve = new SwerveSubsystem(hardware);
            SwerveDesktopSim.placeRobot(physics, hardware, swerve, new Pose2d(DistanceUnit.INCH.toMeters(30), DistanceUnit.INCH.toMeters(20), Math.toRadians(deg)));
            swerve.periodic();
            AimTarget aim = new AimTarget(swerve, Alliance.BLUE);
            AimTarget.TurretAim turret = aim.addTurret(TurretConstants.kTurrets[0]);
            aim.aimAtPoint(55.5, 59.0);
            aim.Loop();
            double rad = swerve.getHeading(), leftRad = rad + Math.PI / 2;
            double pivotX = 30 + TurretConstants.kTurrets[0].offsetXInches * Math.cos(rad) + TurretConstants.kTurrets[0].offsetYInches * Math.cos(leftRad);
            double pivotY = 20 + TurretConstants.kTurrets[0].offsetXInches * Math.sin(rad) + TurretConstants.kTurrets[0].offsetYInches * Math.sin(leftRad);
            double shotRad = rad + turret.getTurretRad(), far = turret.getDistanceInches();
            worst = Math.max(worst, Math.hypot(pivotX + far * Math.cos(shotRad) - 55.5, pivotY + far * Math.sin(shotRad) - 59.0));
            distanceError = Math.max(distanceError, Math.abs(far - Math.hypot(55.5 - pivotX, 59.0 - pivotY)));
        }
        check("砲台偏移，車頭 12 個方向瞄準最多偏", worst, "in", 0, 0.1);
        check("砲台偏移，距離最多差", distanceError, "in", 0, 0.1);
    }

    /** 兩個瞄準點：過了半場才換到那一半的點，停在半場線上不會來回跳 */
    private static void checkGoalSwitch() {
        check("藍方在左半場，瞄準 x", AimTarget.openingInHalf(Alliance.BLUE, -1)[0], "in", 55.5, 55.5);
        check("藍方在右半場，瞄準 x", AimTarget.openingInHalf(Alliance.BLUE, 1)[0], "in", 88.5, 88.5);
        check("紅方在左半場，瞄準 x", AimTarget.openingInHalf(Alliance.RED, -1)[0], "in", 55.5, 55.5);
        check("紅方在右半場，瞄準 x", AimTarget.openingInHalf(Alliance.RED, 1)[0], "in", 88.5, 88.5);
        check("紅方瞄準 y", AimTarget.openingInHalf(Alliance.RED, 1)[1], "in", 85.0, 85.0);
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
    }

    /** 車上掛兩座：同一個 AimTarget，雙點在截面積中心左右，兩條線不交叉 */
    private static void checkTwoTurrets() {
        TurretConfig front = new TurretConfig("turn", 3.5, 0.0, -1.0, 0.87), back = new TurretConfig("turn2", "turn2Encoder", -3.5, 0.0, 1.0, 1.0, 0.0, -180.0, 180.0);
        double gapError = 0;
        int crossed = 0;
        for (double deg = -180; deg < 180; deg += 15) {
            if (Math.abs(Math.abs(SwerveMath.angleWrapRad(Math.toRadians(deg - 45))) - Math.PI / 2) > Math.toRadians(75)) continue;
            RobotPhysics physics = new RobotPhysics();
            SimHardware hardware = new SimHardware(physics, 0, front);
            SwerveSubsystem swerve = new SwerveSubsystem(hardware);
            SwerveDesktopSim.placeRobot(physics, hardware, swerve, new Pose2d(DistanceUnit.INCH.toMeters(25), DistanceUnit.INCH.toMeters(28), Math.toRadians(deg)));
            swerve.periodic();
            AimTarget aim = new AimTarget(swerve, Alliance.BLUE);
            AimTarget.TurretAim a = new Turret(aim, front).getTarget(), b = new Turret(aim, back).getTarget();
            aim.Init();
            aim.Loop();
            double[] aimA = a.getPoint(), aimB = b.getPoint(), pivotA = aim.getRobot().pivot(front), pivotB = aim.getRobot().pivot(back);
            if (AimTarget.isCrossed(pivotA, pivotB, aimA, aimB)) crossed++;
            double[] middle = AimTarget.openingInHalf(Alliance.BLUE, -1);
            gapError = Math.max(gapError, Math.hypot((aimA[0] + aimB[0]) / 2 - middle[0], (aimA[1] + aimB[1]) / 2 - middle[1]));
        }
        check("車上兩座：瞄準線交叉", crossed, "次", 0, 0);
        check("車上兩座：兩點的中間離瞄準點", gapError, "in", 0, 0.01);
    }

    /** 雙點：車子在整個場地各處、原地轉兩圈，兩點固定不動、瞄準線不交叉、不會來回對調 */
    private static void checkPairAim() {
        double[][] offsets = {{3.5, 0.0, -3.5, 0.0}, {0.0, 3.5, 0.0, -3.5}, {3.5, 3.0, -3.5, -3.0}};   // 前後、左右、斜對角
        Random noise = new Random(1);
        double gap = AimConstants.kPairGapInches;
        int cases = 0, crossed = 0, extraSwaps = 0;
        for (Alliance alliance : Alliance.values()) {
            for (double x = 9; x <= 135; x += 9) {
                for (double y = 9; y <= 135; y += 9) {
                    int half = AimTarget.pickHalf(x, 0);
                    double[] goal = AimTarget.openingInHalf(alliance, half);
                    if ((goal[0] - x) * -half < 1 || Math.hypot(goal[0] - x, goal[1] - y) < 24) continue;   // 只看開口外面
                    for (double[] o : offsets) {
                        int side = 0, swaps = 0;
                        for (int step = 0; step < 1440; step++) {
                            double rad = Math.toRadians(0.5 * step + 1.4 * (noise.nextDouble() - 0.5)), cos = Math.cos(rad), sin = Math.sin(rad);
                            double[] a = {x + o[0] * cos - o[1] * sin, y + o[0] * sin + o[1] * cos};
                            double[] b = {x + o[2] * cos - o[3] * sin, y + o[2] * sin + o[3] * cos};
                            int next = AimTarget.pickSide(goal, a, b, side, gap);
                            double[][] aim = AimTarget.splitGoal(goal, next, gap);
                            // 從正側面看，兩點幾乎在同一個方向：對調時砲台轉不到容許誤差，不算
                            double moveRad = Math.max(angleBetween(a, aim[0], aim[1]), angleBetween(b, aim[0], aim[1]));
                            if (side != 0 && next != side && moveRad > Math.toRadians(TurretConstants.kReadyToleranceDeg)) swaps++;
                            side = next;
                            cases++;
                            if (AimTarget.isCrossed(a, b, aim[0], aim[1])) crossed++;
                        }
                        extraSwaps += Math.max(0, swaps - 4);   // 轉兩圈最多對調 4 次
                    }
                }
            }
        }
        double[][] pair = AimTarget.splitGoal(new double[]{10, 20}, 1, gap), same = AimTarget.splitGoal(new double[]{10, 20}, 1, 0);
        check("雙砲台試了幾種位置與車頭方向", cases, "種", 100000, 1e9);
        check("兩條瞄準線交叉", crossed, "次", 0, 0);
        check("左右來回對調，而且砲台要轉超過容許誤差", extraSwaps, "次", 0, 0);
        check("雙點：兩點隔多遠", pair[0][1] - pair[1][1], "in", gap - 1e-9, gap + 1e-9);
        check("單點：兩點隔多遠", Math.abs(same[0][1] - same[1][1]), "in", 0, 0);
    }

    /** 從 from 看，p 和 q 差多少角度 (rad) */
    private static double angleBetween(double[] from, double[] p, double[] q) {
        return Math.abs(SwerveMath.angleWrapRad(Math.atan2(p[1] - from[1], p[0] - from[0]) - Math.atan2(q[1] - from[1], q[0] - from[0])));
    }

    /** 從網頁貼回來的兩行有沒有貼錯：少貼一行、格數不同，比賽時查表會當掉或查錯 */
    private static void checkFlywheelTable() {
        section("8. 飛輪的距離表", "<車名>_Constants.java 每座砲台的 distanceInches、rpm");
        for (ShooterUnit unit : kShooters) {
            String side = kShooters.size() < 2 ? "" : "砲台 " + unit.name + "：";
            double[] dist = unit.distanceInches, rpm = unit.rpm;
            check(side + "距離與轉速的格數差", dist.length - rpm.length, "格", 0, 0);
            int wrong = 0;
            for (int i = 1; i < dist.length; i++) if (!(dist[i] > dist[i - 1])) wrong++;
            check(side + "距離沒有由小到大", wrong, "處", 0, 0);
        }
    }

    /** 每個 OpMode 都真的 INIT → START → STOP 一次：抓「一按就當掉」的程式，也確認車子會動、自動接手動位置不會跑掉 */
    /** 每台車的參數都有填；選錯車、沒選車時不准跑 */
    private static void checkRobots() {
        section("各車參數", "robot/ 底下每台車");
        try {
            for (RobotConfig robot : RobotConfig.kRobots) {
                List<String> missing = new ArrayList<>();
                for (java.lang.reflect.Field group : RobotConfig.class.getFields()) {
                    if (java.lang.reflect.Modifier.isStatic(group.getModifiers()) || group.getType() == String.class) continue;
                    for (java.lang.reflect.Field field : group.getType().getFields()) {
                        if (field.get(group.get(robot)) == null) missing.add(group.getName() + "." + field.getName());
                    }
                }
                String shooters = robot.shooterProblem();
                if (shooters != null) missing.add(shooters);
                count("車 " + robot.name + " 的參數都有填" + (missing.isEmpty() ? "" : "，少了 " + missing), missing.isEmpty());
            }
        } catch (IllegalAccessException e) {
            count("各車參數：" + e.getMessage(), false);
        }
        // 每座砲台一段：少填、名字不對、太多座都要說是哪一台車、哪一座
        class miniBot_Constants extends RobotConfig {
            miniBot_Constants(String... names) {
                for (String unit : names) addShooter(unit).turretServoName = "turn";
            }
        }
        count("沒有砲台的車：不算少填", new miniBot_Constants().shooterProblem() == null);
        String less = new miniBot_Constants("A").shooterProblem();
        count("砲台少填會說是哪台車、哪一座、少什麼", less.contains("miniBot") && less.contains("砲台 A") && less.contains("turretOffsetXInches")
                && less.contains("rpm") && !less.contains("turretServoName"));
        count("兩座都叫 A、有三座：不准", new miniBot_Constants("B").shooterProblem().contains("要叫 A")
                && new miniBot_Constants("A", "B", "C").shooterProblem().contains("最多兩座"));
        count("只有一台、沒選：可以跑", RobotConfig.problem(null, "A", 1) == null);
        count("兩台以上、沒選：不准跑", RobotConfig.problem(null, "A", 2) != null);
        count("選的跟載入的不同：不准跑", RobotConfig.problem("B", "A", 2) != null);
        count("選的跟載入的一樣：可以跑", RobotConfig.problem("B", "B", 2) == null);
    }

    /** 「寫進程式」：在三個常數檔的複本上改，確認每個都找得到、只改到該改的那一個（不會動到真的檔案） */
    private static void checkConstantsWriter(Path teamcode) {
        section("寫回 Constants：在複本上試寫", "名稱改過、檔案排版變了就會不通過");
        String own = "robot/" + RobotConfig.current.name + "_Constants.java";   // 各車的值實際寫在這裡
        try (java.util.stream.Stream<Path> files = Files.list(teamcode.resolve("robot"))) {
            for (RobotConfig robot : RobotConfig.kRobots) ConstantsWriter.robotFile(teamcode, robot.name);
            count("robot/ 裡每個 _Constants.java 都在車的清單裡",
                    files.filter(file -> file.toString().endsWith("_Constants.java")).count() == RobotConfig.kRobots.length);
            count("不認識的車名就不寫", refusesRobot(teamcode, "../Swerve/x") && refusesRobot(teamcode, "noSuchRobot"));
        } catch (IOException | IllegalArgumentException e) {
            count("找車的參數檔：" + e.getMessage(), false);
        }
        String main = "Swerve/Constants.java", pedro = "Swerve/pedro/PedroConstants.java", mech = "subsystem/SubsystemConstants.java";
        String[][] numbers = {{main, "DriveConstants", "kDriveKsPower"},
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
                {mech, "FlywheelConstants", "kF"}, {mech, "FlywheelConstants", "kP"}, {mech, "ShooterA", "turretEncoderOffsetDeg"},
                {mech, "TurretConstants", "kMinAngleDeg"}, {mech, "TurretConstants", "kMaxAngleDeg"}, {mech, "TurretConstants", "kP"},
                {mech, "TurretConstants", "kD"}, {mech, "TurretConstants", "kF"}, {mech, "TurretConstants", "kV"},
                {mech, "TurretConstants", "kDeadbandDeg"}, {mech, "TurretConstants", "kMaxPower"},
                {mech, "ShooterA", "turretCenterPosition"}, {mech, "TurretConstants", "kMinPosition"}, {mech, "TurretConstants", "kMaxPosition"}, {mech, "TurretConstants", "kServoLeadSec"},
                {mech, "ShooterA", "turretDirection"}, {mech, "ShooterA", "turretEncoderDirection"}};
        List<ConstantsWriter.Edit> edits = new ArrayList<>();
        for (int i = 0; i < numbers.length; i++) {
            edits.add(new ConstantsWriter.Edit(numbers[i][0], numbers[i][1], numbers[i][2], (7000 + i) + ".5"));
        }
        String[] pods = {"kFrontLeftPod", "kFrontRightPod", "kBackLeftPod", "kBackRightPod"};
        for (int i = 0; i < 4; i++) {
            edits.add(new ConstantsWriter.Edit(main, "DriveConstants", pods[i], "new PidfGains(7.1, 7.2, 7.3)"));
            edits.add(new ConstantsWriter.Edit(main, "DriveConstants", pods[i] + ".driveMotorReversed", String.valueOf(!DriveConstants.kAllPods[i].driveMotorReversed)));
            edits.add(new ConstantsWriter.Edit(main, "DriveConstants", pods[i] + ".turnServoReversed", String.valueOf(!DriveConstants.kAllPods[i].turnServoReversed)));
            edits.add(new ConstantsWriter.Edit(main, "DriveConstants", pods[i] + ".analogMinVolts", "0.1" + i));
            edits.add(new ConstantsWriter.Edit(main, "DriveConstants", pods[i] + ".analogMaxVolts", "3.1" + i));
            edits.add(new ConstantsWriter.Edit(main, "DriveConstants", pods[i] + ".turnHalfSpeedPower", "0.5" + i));
            edits.add(new ConstantsWriter.Edit(main, "DriveConstants", pods[i] + ".fallbackOffsetDeg", "77." + i));
        }
        edits.add(new ConstantsWriter.Edit(main, "GyroConstants", "kPinpointXPodDirection", "GoBildaPinpointDriver.EncoderDirection." + (isForward(GyroConstants.kPinpointXPodDirection) ? "REVERSED" : "FORWARD")));
        edits.add(new ConstantsWriter.Edit(main, "GyroConstants", "kPinpointYPodDirection", "GoBildaPinpointDriver.EncoderDirection." + (isForward(GyroConstants.kPinpointYPodDirection) ? "REVERSED" : "FORWARD")));
        edits.add(new ConstantsWriter.Edit(pedro, "pedro", "kBrakeAtEnd", String.valueOf(!PedroConstants.kBrakeAtEnd)));
        edits.add(new ConstantsWriter.Edit(pedro, "pedro", "kCosineScale", String.valueOf(!PedroConstants.kCosineScale)));
        edits.add(new ConstantsWriter.Edit(mech, "ShooterA", "distanceInches", "{7.0, 8.0}"));
        edits.add(new ConstantsWriter.Edit(mech, "ShooterA", "rpm", "{7.0, 9.0}"));
        edits.add(new ConstantsWriter.Edit(mech, "ShooterA", "turretAngleTrimDeg", "-2.5"));
        if (kShooters.size() == 2) {   // 單砲台車的檔案沒有雙砲台的行
            edits.add(new ConstantsWriter.Edit(mech, "AimConstants", "kPairGapInches", "7.25"));
            edits.add(new ConstantsWriter.Edit(mech, "ShooterB", "turretCenterPosition", "0.123"));
        }
        for (String name : new String[]{"kIdleRollerPower", "kIntakeRollerPower", "kShootFeederPower"}) {
            edits.add(new ConstantsWriter.Edit(mech, "IntakeConstants", name, "0.123"));
        }
        edits.add(new ConstantsWriter.Edit(mech, "FlywheelConstants", "kRpmOffset", "-75"));
        edits.add(new ConstantsWriter.Edit(main, "GyroConstants", "kControlHubLogoFacing", "RevHubOrientationOnRobot.LogoFacingDirection.TEST"));
        edits.add(new ConstantsWriter.Edit(main, "GyroConstants", "kControlHubUsbFacing", "RevHubOrientationOnRobot.UsbFacingDirection.TEST"));
        try {
            Path copy = Files.createTempDirectory("swerve-constants");
            int changedLines = 0;
            for (String file : new String[]{main, pedro, mech, own}) {
                Files.createDirectories(copy.resolve(file).getParent());
                Files.copy(teamcode.resolve(file), copy.resolve(file));
            }
            count("只核對：列出全部還沒寫的，檔案沒動", new JSONObject(ConstantsWriter.reply(copy, edits, true, RobotConfig.current.name)).getJSONArray("changes").length() == edits.size()
                    && Files.readString(copy.resolve(own)).equals(Files.readString(teamcode.resolve(own))));
            count("每個參數都找得到並寫入", ConstantsWriter.write(copy, edits, RobotConfig.current.name).size() == edits.size());
            count("再寫一次不會有變化", ConstantsWriter.write(copy, edits, RobotConfig.current.name).isEmpty());
            count("寫完再核對：都一樣", new JSONObject(ConstantsWriter.reply(copy, edits, true, RobotConfig.current.name)).getJSONArray("changes").length() == 0);
            for (String file : new String[]{main, pedro, mech, own}) {
                List<String> before = Files.readAllLines(teamcode.resolve(file)), after = Files.readAllLines(copy.resolve(file));
                for (int i = 0; i < before.size(); i++) if (!before.get(i).equals(after.get(i))) changedLines++;
            }
            count("只動到要改的那幾行", changedLines == edits.size() - 8);
            String pod = Files.readString(copy.resolve(own)).replaceAll("(?s).*(drive\\.kBackLeftPod = .*?)\"back_left.*", "$1");
            count("每個值都寫在對的位置", pod.contains("/* 驅動反轉 */ " + !DriveConstants.kBackLeftPod.driveMotorReversed + ", /* 轉向反轉 */ " + !DriveConstants.kBackLeftPod.turnServoReversed + ",")
                    && pod.contains("/* minV, maxV */ 0.12, 3.12,") && pod.contains("/* 半速功率 */ 0.52,") && pod.contains("/* fallbackOffsetDeg */ 77.2,"));
            count("值的種類不對就不寫", refuses(copy, new ConstantsWriter.Edit(main, "DriveConstants", "kFrontLeftPod.turnServoReversed", "1.0"))
                    && refuses(copy, new ConstantsWriter.Edit(main, "DriveConstants", "kFrontLeftPod.podName", "1.0")));
            count("有一個找不到就全部不寫", refuses(copy, new ConstantsWriter.Edit(main, "AutoConstants", "kPTranslation", "1.0"),
                    new ConstantsWriter.Edit(main, "AutoConstants", "kNoSuchName", "1.0")));
            checkUnitWriter(copy, own);
        } catch (IOException | JSONException | IllegalArgumentException e) {
            count("寫回 Constants：" + e.getMessage(), false);
        }
    }

    /** 每座砲台一段：寫 A 只能動 A、寫 B 只能動 B（都在複本上） */
    private static void checkUnitWriter(Path copy, String own) throws IOException {
        Path file = copy.resolve(own);
        for (ShooterUnit unit : RobotConfig.current.shooters) {
            List<String> before = Files.readAllLines(file);
            ConstantsWriter.write(copy, unitEdits(unit.name), RobotConfig.current.name);
            List<String> after = Files.readAllLines(file);
            int mine = 0, others = 0;
            for (int i = 0; i < before.size(); i++) {
                if (before.get(i).equals(after.get(i))) continue;
                if (after.get(i).trim().startsWith(unit.name.toLowerCase(Locale.ROOT) + ".")) mine++;
                else others++;
            }
            check("寫砲台 " + unit.name + "：改到自己的", mine, "行", 10, 10);
            check("寫砲台 " + unit.name + "：改到別的", others, "行", 0, 0);
        }
        // 排版不同也要對：一行寫好幾個、變數名稱自己取、舊的那行留成註解
        Path mini = copy.resolve("robot/mini_Constants.java");
        Files.writeString(mini, "ShooterUnit front = addShooter(\"A\"); front.rpm = new double[]{1, 2}; front.turretAngleTrimDeg = 0;   // front.rpm = 9;\n"
                + "//ShooterUnit old = addShooter(\"B\");\nShooterUnit back = addShooter(\"B\"); back.rpm = front.rpm; back.turretAngleTrimDeg = 0;\n");
        ConstantsWriter.write(copy, List.of(unitEdit("B", "rpm", "{5.0, 6.0}"), unitEdit("B", "turretAngleTrimDeg", "-1.5")), "mini");
        String text = Files.readString(mini);
        count("一行寫好幾個：只改 B", text.contains("front.rpm = new double[]{1, 2}; front.turretAngleTrimDeg = 0;   // front.rpm = 9;")
                && text.contains("back.rpm = new double[]{5.0, 6.0}; back.turretAngleTrimDeg = -1.5;"));
        for (String[] bad : new String[][]{{"B", "turretServoName", "1.0"}, {"B", "rpm", "1.0"}, {"B", "turretAngleTrimDeg", "{1.0}"}, {"B", "turretOffsetXInches", "1.0"}, {"A", "distanceInches", "{1.0}"}}) {
            boolean refused = false;
            try {
                ConstantsWriter.write(copy, List.of(unitEdit("A", "rpm", "{7.0}"), unitEdit(bad[0], bad[1], bad[2])), "mini");
            } catch (IllegalArgumentException e) {
                refused = Files.readString(mini).equals(text);
            }
            count("砲台 " + bad[0] + " 的 " + bad[1] + " = " + bad[2] + "：種類不對或沒有這一行，全部不寫", refused);
        }
        if (RobotConfig.current.shooters.size() < 2) count("沒有第二座就不能寫 B", refuses(copy, unitEdit("B", "rpm", "{1.0}")));
    }

    private static ConstantsWriter.Edit unitEdit(String unit, String name, String value) {
        return new ConstantsWriter.Edit("subsystem/SubsystemConstants.java", "Shooter" + unit, name, value);
    }

    /** 一座砲台能寫的全部，值跟前面寫過的都不一樣 */
    private static List<ConstantsWriter.Edit> unitEdits(String unit) {
        List<ConstantsWriter.Edit> edits = new ArrayList<>();
        int i = 0;
        for (String name : new String[]{"turretDirection", "turretOffsetXInches", "turretOffsetYInches", "turretCenterPosition", "turretEncoderDirection", "turretEncoderOffsetDeg", "turretAngleTrimDeg"}) {
            edits.add(unitEdit(unit, name, (8000 + i++) + ".5"));
        }
        for (String name : new String[]{"distanceInches", "rpm", "angleRpm"}) edits.add(unitEdit(unit, name, "{" + (8000 + i++) + ".5, 9.5}"));
        return edits;
    }

    private static boolean refusesRobot(Path teamcode, String robot) throws IOException {
        try {
            ConstantsWriter.robotFile(teamcode, robot);
            return false;
        } catch (IllegalArgumentException e) {
            return true;
        }
    }

    /** true = 不肯寫，而且檔案完全沒變 */
    private static boolean refuses(Path copy, ConstantsWriter.Edit... edits) throws IOException {
        String own = "robot/" + RobotConfig.current.name + "_Constants.java";
        String before = Files.readString(copy.resolve(edits[0].file)) + Files.readString(copy.resolve(own));
        try {
            ConstantsWriter.write(copy, List.of(edits), RobotConfig.current.name);
            return false;
        } catch (IllegalArgumentException e) {
            return before.equals(Files.readString(copy.resolve(edits[0].file)) + Files.readString(copy.resolve(own)));
        }
    }

    private static boolean isForward(GoBildaPinpointDriver.EncoderDirection direction) {
        return direction == GoBildaPinpointDriver.EncoderDirection.FORWARD;
    }

    private static void checkDriverHub() {
        section("9. Driver Hub：TeamCode 裡每個 OpMode 都跑一次", "INIT → START → STOP，中間推左搖桿往前");
        RobotPhysics physics = new RobotPhysics();
        SimHardware hardware = new SimHardware(physics, 1);
        System.setProperty("sim.hubTunerPort", "0");   // 0 = 隨便一個空的 port
        DriverHub hub = new DriverHub(physics, hardware, SwerveDesktopSim.kTeleStart);
        count("選單裡有 Swerve_Tuner", hub.entries.stream().anyMatch(e -> e.name.equals("Swerve_Tuner")));
        check("找到的 OpMode", hub.entries.size(), "個", 1, 99);
        for (int i = 0; i < hub.entries.size(); i++) {
            DriverHub.Entry entry = hub.entries.get(i);
            hub.resetPlace();
            double movedCm = runOpMode(hub, physics, hardware, i, entry.autonomous ? 7.0 : 2.0);
            count(entry.name + " 出錯", hub.error.isEmpty());
            print(pad(entry.name, 44) + (hub.error.isEmpty() ? "正常" : hub.error) + mark(hub.error.isEmpty()));
            if (entry.type == Swerve_TeleOp.class || entry.type == Swerve_CustomAuto.class || entry.type == Swerve_PedroAuto.class) {
                check(entry.name + " 開了多遠", movedCm, "cm", entry.autonomous ? 30 : 200, 500);
            }
        }

        hub.resetPlace();
        runOpMode(hub, physics, hardware, indexOf(hub, Swerve_CustomAuto.class), 7.0);   // 前幾秒在射球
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

    /** INIT → 等準備好 → START 跑 runSec 秒 → STOP */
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

    /** 自寫自動從頭跑到完：動作順序、數球，還有數不到球時會不會卡住 */
    static void checkAutoShooting() {
        section("9-2. 自寫自動：射球、吸球、鏟花", "整趟跑完；每次射球前車上都放 4 顆，除非另外寫");
        runAuto("正常", 4, Double.NaN, 1.0, 5 * 4);
        runAuto("只有 3 顆", 3, Double.NaN, 1.0, 5 * 3);
        runAuto("四顆貼著出去", 4, 0.03, 1.0, -1);
        runAuto("飛輪沒力", 4, Double.NaN, 0.5, -1);
        runAuto("射球中 Pinpoint 斷線", 4, Double.NaN, 1.0, -1);
    }

    /** wantedCount = 五次總共要數到幾顆，-1 = 數不準也沒關係，只看會不會卡住 */
    private static void runAuto(String name, int balls, double gapSec, double flywheelPower, int wantedCount) {
        RobotPhysics physics = new RobotPhysics();
        SimHardware hardware = new SimHardware(physics, 1);
        physics.ballGapSec = gapSec;
        physics.flywheelFreeRpm *= flywheelPower;
        hardware.second.ballGapSec = gapSec;
        hardware.second.flywheelFreeRpm *= flywheelPower;
        DriverHub hub = new DriverHub(physics, hardware, SwerveDesktopSim.kTeleStart);
        Gamepad driver = new Gamepad(), operator = new Gamepad();
        hub.resetPlace();
        hub.init(indexOf(hub, Swerve_CustomAuto.class));
        while (hub.isActive() && !hub.isReady()) stepHub(hub, hardware, driver, operator);
        if (name.equals("正常")) check("自寫自動 INIT 後沒有誤報 Pinpoint 斷線", hub.swerve != null && !hub.swerve.isPoseBroken() ? 1 : 0, "", 1, 1);
        hub.start();
        Intake intake = (Intake) field(hub.opMode, "intake");
        List<?> flywheels = (List<?>) field(hub.opMode, "flywheels");
        Flywheel flywheel = (Flywheel) flywheels.get(0);
        Turret turret = (Turret) ((List<?>) field(hub.opMode, "turrets")).get(0);
        boolean pair = flywheels.size() == 2;
        boolean normal = name.equals("正常"), lost = name.contains("斷線");
        double shootStartSec = Double.NaN, longestSec = 0;
        double startSec = physics.tSec, doneSec = Double.NaN, offRpm = 0, offDeg = 0;
        int shots = 0, counted = 0;
        String last = "";
        StringBuilder order = new StringBuilder();
        // 轉角 1（第 1、2 段之間）、轉角 6（第 6、7 段之間）：最近的那一刻與當時車速
        double[][] corners = {{135.04, 7.87, 99, 0, 0}, {72.05, 7.87, 99, 0, 0}};
        double idleSec = Double.NaN, leadSec = Double.NaN;
        print("〔" + name + "〕");
        while (hub.isActive() && physics.tSec < startSec + (lost ? 4 : 45)) {
            if (lost && physics.tSec > startSec + 1.5) hardware.pinpointDead = true;
            boolean wasFeeding = physics.feeding;
            hub.step(Rig.kLoopSec, driver, operator);
            double t = physics.tSec - startSec;
            String state = String.valueOf(field(hub.opMode, "state"));
            int segment = (Integer) field(hub.opMode, "segmentIndex");
            if (!state.equals("SHOOT")) shootStartSec = Double.NaN;
            else if (Double.isNaN(shootStartSec)) shootStartSec = t;
            else longestSec = Math.max(longestSec, t - shootStartSec);
            // 開始送球：車上放好球，記下那一刻準不準
            if (physics.feeding && !wasFeeding) {
                physics.ballsLeft = pair ? (balls + 1) / 2 : balls;   // 雙砲台：兩邊平分
                hardware.second.ballsLeft = balls / 2;
                shots++;
                offRpm = Math.max(offRpm, Math.abs(physics.flywheelRpm - flywheel.getTargetRpm()));
                offDeg = Math.max(offDeg, Math.abs(Math.toDegrees(SwerveMath.angleWrapRad(physics.turretAngleRad
                        - Math.toRadians(turret.getTargetDeg())))));
            }
            if (!physics.feeding && wasFeeding) for (Object wheel : flywheels) counted += ((Flywheel) wheel).getShotCount();
            for (double[] corner : corners) {
                double far = Math.hypot(DistanceUnit.METER.toInches(physics.x) - corner[0], DistanceUnit.METER.toInches(physics.y) - corner[1]);
                if (state.equals("RUN") && far < corner[2]) {
                    corner[2] = far;
                    corner[3] = t;
                    corner[4] = Math.hypot(physics.vx, physics.vy);
                }
            }
            String now = state + "｜" + intake.getMode() + "｜鏟花" + (intake.isRakeDown() ? "放下" : "收起");
            if (!now.equals(last)) {
                if (normal) {
                    print(String.format(Locale.US, "  %5.2f s  %-5s 路徑 %d  進球 %-6s 鏟花%s  飛輪 %4.0f / %4.0f RPM  已射 %d 顆", t, state, segment + 1,
                            intake.getMode(), intake.isRakeDown() ? "放下" : "收起", physics.flywheelRpm, flywheel.getTargetRpm(), physics.ballCount));
                }
                order.append(order.length() == 0 ? "" : " ").append(state.charAt(0)).append(intake.getMode()).append(intake.isRakeDown() ? "↓" : "↑");
                if (segment == 0 && last.startsWith("RUN｜INTAKE") && intake.getMode() == Intake.Mode.IDLE) idleSec = t;
                if (segment == 4 && last.startsWith("RUN｜IDLE") && intake.getMode() == Intake.Mode.INTAKE) leadSec = t;
                last = now;
            }
            if (state.equals("DONE")) {
                doneSec = t;
                break;
            }
            hardware.advance(Rig.kLoopSec);
        }
        if (normal) {
            for (Object line : (List<?>) field(hub.opMode, "results")) print("    " + line);
            count(name + "：動作順序", order.toString().equals("SIDLE↑ SSHOOT↑ RIDLE↑ RINTAKE↑ RIDLE↑ SIDLE↑ SSHOOT↓ RIDLE↓ RINTAKE↓ WINTAKE↓ SINTAKE↓ SSHOOT↓"
                    + " RIDLE↓ WINTAKE↓ RINTAKE↓ RIDLE↓ SIDLE↓ SSHOOT↓ RIDLE↓ RIDLE↑ RINTAKE↑ SINTAKE↑ SSHOOT↑ RIDLE↑ DIDLE↑"));
            check(name + "：開始送球時，飛輪差", offRpm, "RPM", 0, 1.5 * FlywheelConstants.kReadyToleranceRpm);
            check(name + "：開始送球時，砲台差", offDeg, "°", 0, 2 * TurretConstants.kReadyToleranceDeg);
            check(name + "：第 1 段走完到 IDLE", idleSec - corners[0][3], "s", AutoShotConstants.kIntakeOffDelaySec - 0.15, AutoShotConstants.kIntakeOffDelaySec + 0.15);
            check(name + "：第 6 段結束前多久開始吸", corners[1][3] - leadSec, "s", AutoShotConstants.kIntakeLeadSec - 0.15, AutoShotConstants.kIntakeLeadSec + 0.15);
            check(name + "：第 1、2 段之間的車速", corners[0][4], "m/s", 0.2, 2);
            check(name + "：第 6、7 段之間的車速", corners[1][4], "m/s", 0.2, 2);
        }
        if (lost) {
            count(name + "：停止送球、飛輪斷電", !physics.feeding && !physics.flywheelEnabled && last.startsWith("FAULT"));
            print("  停在 " + last + "，送球 " + physics.feeding + "，飛輪通電 " + physics.flywheelEnabled);
            stopHub(hub, hardware, driver, operator);
            return;
        }
        int fired = physics.ballCount + (pair ? hardware.second.ballCount : 0);
        check(name + "：射球次數", shots, "次", flywheelPower < 1 ? 4 : 5, 5);
        check(name + "：一次射球最久", longestSec, "s", 0, AutoShotConstants.kReadyTimeoutSec + AutoShotConstants.kFeedTimeoutSec + 0.1);
        if (wantedCount >= 0) {
            check(name + "：數到", counted, "顆", wantedCount, wantedCount);
            check(name + "：真的射出", fired, "顆", wantedCount, wantedCount);
        } else print("  數到 " + counted + " 顆，真的射出 " + fired + " 顆");
        // 自動 30 s 到就會停；異常時多等的時間可能讓最後一段走不完
        if (normal) check(name + "：整趟", doneSec, "s", 5, 30);
        else print("  " + (Double.isNaN(doneSec) ? "30 s 到時還沒跑完，停在 " + last : String.format(Locale.US, "整趟 %.1f s", doneSec)));
        stopHub(hub, hardware, driver, operator);
    }

    /** 讀 OpMode 的 private 欄位 */
    private static Object field(Object object, String name) {
        try {
            java.lang.reflect.Field field = object.getClass().getDeclaredField(name);
            field.setAccessible(true);
            return field.get(object);
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("找不到欄位 " + name, e);
        }
    }

    /** 共用的程式每台車都有，只給一台車的別台看不到 */
    private static void checkPrograms() {
        section("9-3. 只看得到這台車的程式", "RobotConfig.registerOpModes()");
        RobotPhysics physics = new RobotPhysics();
        SimHardware hardware = new SimHardware(physics, 1);
        DriverHub hub = new DriverHub(physics, hardware, SwerveDesktopSim.kTeleStart);
        List<Class<?>> shown = hub.entries.stream().map(entry -> entry.type).collect(java.util.stream.Collectors.toList());
        count("Swerve_TeleOp 看得到", shown.contains(Swerve_TeleOp.class));
        hub.init(indexOf(hub, Swerve_TeleOp.class));
        for (int i = 0; i < 400 && hub.isActive() && !hub.isReady(); i++) stepHub(hub, hardware, new Gamepad(), new Gamepad());
        int turrets = ((List<?>) field(hub.opMode, "turrets")).size(), flywheels = ((List<?>) field(hub.opMode, "flywheels")).size();
        count("手動程式的砲台、飛輪數量跟這台車寫的一樣", hub.error.isEmpty() && turrets == kShooters.size() && flywheels == kShooters.size());
        stopHub(hub, hardware, new Gamepad(), new Gamepad());
        for (RobotConfig robot : RobotConfig.kRobots) {
            for (Class<?> type : robot.opModes) {
                // 少了 @Disabled，SDK 會再登記一次，每台車都看得到
                count(type.getSimpleName() + " 有 @Disabled", type.isAnnotationPresent(com.qualcomm.robotcore.eventloop.opmode.Disabled.class));
            }
        }
        // 現在沒有哪台車有自己的程式，所以放一支假的進去試登記的機制
        for (RobotConfig robot : RobotConfig.kRobots) {
            robot.opModes.add(OwnProgram.class);
            List<Class<?>> now = new DriverHub(physics, hardware, SwerveDesktopSim.kTeleStart).entries.stream().map(entry -> entry.type).collect(java.util.stream.Collectors.toList());
            count("只給 " + robot.name + " 的程式" + (robot == RobotConfig.current ? "看得到" : "看不到（別台車的）"), now.contains(OwnProgram.class) == (robot == RobotConfig.current));
            robot.opModes.remove(OwnProgram.class);
        }
        RobotConfig.current.opModes.add(OwnProgram.class);
        try {
            RobotConfig.saveSelection("沒有這台車");
            count("選的車跟載入的不同：只剩共用的程式", new DriverHub(physics, hardware, SwerveDesktopSim.kTeleStart).entries.size() == shown.size());
            RobotConfig.saveSelection(RobotConfig.current.name);
        } catch (IOException e) {
            throw new IllegalStateException(e);
        } finally {
            RobotConfig.current.opModes.remove(OwnProgram.class);
        }
    }

    @com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "只給一台車的程式")
    @com.qualcomm.robotcore.eventloop.opmode.Disabled
    public static final class OwnProgram extends com.qualcomm.robotcore.eventloop.opmode.OpMode {
        @Override
        public void init() {
        }

        @Override
        public void loop() {
        }
    }

    /** 雙砲台：瞄準點對不對，而且兩座都準備好才送球 */
    private static void checkPairShooting() {
        section("9-1. 雙砲台：瞄準點與送球", "Swerve_TeleOp");
        RobotPhysics physics = new RobotPhysics();
        SimHardware hardware = new SimHardware(physics, 1);
        DriverHub hub = new DriverHub(physics, hardware, SwerveDesktopSim.kTeleStart);
        Gamepad driver = new Gamepad(), operator = new Gamepad();
        try {
            hub.resetPlace();
            hub.init(indexOf(hub, Swerve_TeleOp.class));
            while (hub.isActive() && !hub.isReady()) stepHub(hub, hardware, driver, operator);
            hub.start();
            hub.placeCar(100, 25, 90);

            // B 的飛輪跟 A 一樣要時間加速，邊跑也一樣跟得上
            int[] ready = {0, 0};
            for (int i = 1; i <= 400; i++) {
                LiveTune.snapshot();
                stepHub(hub, hardware, driver, operator);
                if (LiveTune.snapshot() == null) continue;
                for (int k = 0; k < 2; k++) {
                    double[] wheel = view(k == 0 ? "flywheel" : "flywheel2");
                    if (ready[k] == 0 && wheel[0] > 0 && Math.abs(wheel[1] - wheel[0]) < FlywheelConstants.kReadyToleranceRpm) ready[k] = i;
                }
            }
            check("A 的飛輪加速", ready[0] * Rig.kLoopSec, "s", 0.3, 4);
            check("B 的飛輪加速，跟 A 差", Math.abs(ready[1] - ready[0]) * Rig.kLoopSec, "s", 0, 0.5);
            double[] lag = {0, 0};
            double targetGap = 0, distanceGap = 0;
            for (int i = 0; i < 240; i++) {
                driver.left_stick_x = i / 60 % 2 == 0 ? 0.5f : -0.5f;
                stepHub(hub, hardware, driver, operator);
                double[] a = view("flywheel"), b = view("flywheel2");
                lag[0] = Math.max(lag[0], Math.abs(a[1] - a[0]));
                lag[1] = Math.max(lag[1], Math.abs(b[1] - b[0]));
                targetGap = Math.max(targetGap, Math.abs(a[0] - b[0]));
                distanceGap = Math.max(distanceGap, Math.abs(view("turret")[8] - view("turret2")[8]));
            }
            driver.left_stick_x = 0;
            check("邊跑時，A、B 落後目標的差", Math.abs(lag[0] - lag[1]), "RPM", 0, 150);
            check("邊跑時，A、B 離目標的差（兩座前後隔 7）", distanceGap, "in", 0, 7.01);
            print("邊跑時 A、B 目標轉速最多差 " + Math.round(targetGap) + " RPM；落後 A " + Math.round(lag[0]) + "、B " + Math.round(lag[1]));
            hub.placeCar(100, 25, 90);

            // 修正各自獨立
            double still = TurretConstants.kType == TurretConstants.Type.CR ? TurretConstants.kDeadbandDeg : 0.5;   // CR 型在死區內就不動
            LiveTune.set("secondTrim", "4");
            for (int i = 0; i < 60; i++) live(hub, hardware);
            check("只修 B 4°：A 的實際轉向跟目標差", SwerveMath.angleWrapRad(physics.turretAngleRad - Math.toRadians(view("turret")[3] + kShooters.get(0).turretAngleTrimDeg)) * 180 / Math.PI, "°", -still, still);
            check("只修 B 4°：B 的實際轉向多轉", SwerveMath.angleWrapRad(hardware.second.turretAngleRad - Math.toRadians(view("turret2")[3])) * 180 / Math.PI, "°", 4 - still, 4 + still);
            LiveTune.set("secondTrim", "0");
            if (TurretConstants.kType == TurretConstants.Type.CR) {
                for (int i = 0; i < 60; i++) live(hub, hardware);
                double aRad = physics.turretAngleRad, bRad = hardware.second.turretAngleRad, offsetDeg = kShooters.get(1).turretEncoderOffsetDeg;
                LiveTune.set("secondOffset", String.valueOf(offsetDeg + 90));
                for (int i = 0; i < 100; i++) live(hub, hardware);
                double turnDeg = 90 / TurretConstants.kEncoderGearRatio * kShooters.get(1).turretEncoderDirection;
                check("B 零點加 90°：A 轉了", Math.toDegrees(physics.turretAngleRad - aRad), "°", -1, 1);
                check("B 零點加 90°：B 轉的跟算的差", Math.toDegrees(hardware.second.turretAngleRad - bRad) - turnDeg, "°", -2 * still, 2 * still);
                LiveTune.set("secondOffset", String.valueOf(offsetDeg));
            }
            for (int points = 0; points <= 1; points++) {
                String name = points == 0 ? "單點：" : "雙點：";
                LiveTune.set("pairPoints", String.valueOf(points));
                for (int i = 0; i < 100; i++) live(hub, hardware);
                double[] a = view("turret"), b = view("turret2"), goal = AimTarget.openingInHalf(view("goals")[1] < 72 ? Alliance.BLUE : Alliance.RED, 1);
                check(name + "A、B 的瞄準點隔", Math.hypot(a[6] - b[6], a[7] - b[7]), "in", points * AimConstants.kPairGapInches - 1e-6, points * AimConstants.kPairGapInches + 1e-6);
                check(name + "兩點中間離截面積中心", Math.hypot((a[6] + b[6]) / 2 - goal[0], (a[7] + b[7]) / 2 - goal[1]), "in", 0, 1e-6);

                driver.right_trigger = 1;
                for (int i = 0; i < 20; i++) stepHub(hub, hardware, driver, operator);
                count(name + "兩座都好了，按 RT 會送球", physics.feeding);
                driver.right_trigger = 0;
                for (int i = 0; i < 3; i++) stepHub(hub, hardware, driver, operator);
                count(name + "放開 RT 就停", !physics.feeding);

                // B 的飛輪沒到轉速：A 好了也不能送
                hardware.secondWheelStuck = true;
                driver.right_trigger = 1;
                for (int i = 0; i < 5; i++) stepHub(hub, hardware, driver, operator);
                count(name + "B 還沒到轉速，不送球", !physics.feeding);
                hardware.secondWheelStuck = false;
                driver.right_trigger = 0;
                for (int i = 0; i < 3; i++) stepHub(hub, hardware, driver, operator);
            }
            stopHub(hub, hardware, driver, operator);
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    /** 即時調整：手動跑著的時候從網頁改，真的有改到正在跑的程式 */
    private static void checkLiveTune() {
        section("10. 即時調整：手動跑著的時候改左右修正、轉速", "走的是網頁用的 LiveTune.set() 與 snapshot()");
        RobotPhysics physics = new RobotPhysics();
        SimHardware hardware = new SimHardware(physics, 1);
        DriverHub hub = new DriverHub(physics, hardware, SwerveDesktopSim.kTeleStart);
        hub.resetPlace();
        int index = indexOf(hub, Swerve_TeleOp.class);
        Gamepad driver = new Gamepad(), operator = new Gamepad();
        try {
            // 10-1 擺好車子、改左右修正：砲台真的轉到那個方向
            hub.init(index);
            while (hub.isActive() && !hub.isReady()) stepHub(hub, hardware, driver, operator);
            hub.start();
            live(hub, hardware);
            count("一開始就知道車子在場地哪裡", Math.hypot(view("pose")[0] - TeleOpStartConstants.kStartXInches, view("pose")[1] - TeleOpStartConstants.kStartYInches) < 1);
            boolean pair = kShooters.size() == 2;
            if (pair) LiveTune.set("pairPoints", "0");   // 單點 = 兩座都瞄正中央，才算得出該轉到幾度
            hub.placeCar(100, 40, 90);
            LiveTune.set("turretTrim", "4");
            for (int i = 0; i < 100; i++) live(hub, hardware);
            double[] middle = AimTarget.openingInHalf(Alliance.RED, 1);
            boolean blue = Math.abs(view("goals")[3] - 59) < 1;
            if (blue) middle = AimTarget.openingInHalf(Alliance.BLUE, 1);
            double wantDeg = Math.toDegrees(Math.atan2(middle[1] - 40 - view("turret")[0], middle[0] - 100 + view("turret")[1])) - 90;   // 車頭 90° 時，轉軸偏左 = 場地 x 變小
            double near = TurretConstants.kType == TurretConstants.Type.CR ? TurretConstants.kDeadbandDeg : 1;   // CR 型在死區內就不動
            check("拖過車子、往左修 4° 之後，砲台角度差", Math.abs(SwerveMath.angleWrapRad(Math.toRadians(wantDeg - view("turret")[2]))) * 180 / Math.PI, "°", 0, near);
            check("往左修 4° 時，畫面上砲台離目標", Math.abs(Math.IEEEremainder(hub.getTurretDeg(physics.turretAngleRad) - hub.getTurretTargetDeg(), 360.0)), "°", 0, near);

            // 10-1-1 SERVO 型：拉正前方，模擬的砲台真的跟著轉；提前量也收得到
            if (TurretConstants.kType == TurretConstants.Type.SERVO) {
                double fromDeg = Math.toDegrees(physics.turretAngleRad), moved = 0.05 * TurretConstants.kServoRangeDeg / TurretConstants.kGearRatio;
                LiveTune.set("turretCenter", String.valueOf(kShooters.get(0).turretCenterPosition - 0.05));
                LiveTune.set("turretLead", "0.2");
                for (int i = 0; i < 100; i++) live(hub, hardware);
                check("正前方減 0.05，砲台轉了", Math.abs(Math.toDegrees(physics.turretAngleRad) - fromDeg), "°", moved - 1, moved + 1);
            if (pair) LiveTune.set("pairPoints", "1");
                JSONObject servo = LiveTune.snapshot().getJSONObject("values");
                count("正前方與提前量都改到了", Math.abs(servo.getDouble("turretCenter") - kShooters.get(0).turretCenterPosition + 0.05) < 1e-6 && servo.getDouble("turretLead") == 0.2);
                LiveTune.set("turretCenter", String.valueOf(kShooters.get(0).turretCenterPosition));
                LiveTune.set("turretLead", String.valueOf(TurretConstants.kServoLeadSec));
                for (int i = 0; i < 100; i++) live(hub, hardware);

                // 10-1-2 量伺服：從現在的位置慢慢轉，不會跳；兩端填了就不會超出去
                double hold = physics.turretServoRad;
                LiveTune.set("autoAim", "2");
                for (int i = 0; i < 3; i++) live(hub, hardware);
                check("切到量伺服，砲台跳了", Math.toDegrees(Math.abs(physics.turretServoRad - hold)), "°", 0, 1);
                double fromPosition = value("servoPosition"), goPosition = fromPosition > 0.5 ? fromPosition - 0.3 : fromPosition + 0.3, startSec = physics.tSec;
                LiveTune.set("servoPosition", String.valueOf(goPosition));
                double positionDeg = TurretConstants.kServoRangeDeg / TurretConstants.kGearRatio * kShooters.get(0).turretDirection;
                while (physics.tSec - startSec < 10 && Math.abs(Math.toDegrees(physics.turretServoRad) / positionDeg + kShooters.get(0).turretCenterPosition - goPosition) > 0.002) live(hub, hardware);
                check("量伺服轉 0.3 花的時間", physics.tSec - startSec, "s", 2.8, 4.0);
                LiveTune.set("turretMin", "0.86");
                LiveTune.set("turretMax", "0.88");
                LiveTune.set("autoAim", "1");
                for (int i = 0; i < 100; i++) live(hub, hardware);
                double endPosition = Math.toDegrees(physics.turretServoRad) / positionDeg + kShooters.get(0).turretCenterPosition;
                check("填了兩端 0.86 ~ 0.88，伺服位置", endPosition, "", 0.859, 0.881);
                LiveTune.set("turretMin", String.valueOf(TurretConstants.kMinPosition));
                LiveTune.set("turretMax", String.valueOf(TurretConstants.kMaxPosition));
                for (int i = 0; i < 100; i++) live(hub, hardware);
            }

            // 10-2 轉速
            LiveTune.set("flywheelMode", "1");
            LiveTune.set("fixedRpm", "2500");
            live(hub, hardware);
            check("固定轉速", view("flywheel")[0], "RPM", 2500, 2500);
            LiveTune.set("flywheelMode", "0");
            LiveTune.set("rpmOffset", "0");
            live(hub, hardware);
            double before = view("flywheel")[0];
            LiveTune.set("rpmOffset", "9999");   // 超出範圍要被擋在 500
            live(hub, hardware);
            check("依距離時多加的轉速（給 9999）", view("flywheel")[0] - before, "RPM", 500, 500);

            // 10-3 翹頭的三個滑桿真的改到底盤
            for (String[] item : new String[][]{{"maxDecel", "4"}, {"maxAccel", "4"}, {"startPush", "0.5"}}) LiveTune.set(item[0], item[1]);
            live(hub, hardware);
            count("翹頭的三個滑桿都收到", value("maxDecel") == 4 && value("maxAccel") == 4 && value("startPush") == 0.5);
            LiveTune.set("maxDecel", String.valueOf(OIConstants.kTeleMaxDecelMps2));
            LiveTune.set("maxAccel", String.valueOf(OIConstants.kTeleMaxAccelMps2));
            LiveTune.set("startPush", String.valueOf(OIConstants.kTeleMaxPushPower));
            LiveTune.set("turretTrim", "0");   // 下面算的落點就是瞄準點
            live(hub, hardware);

            // 10-3-1 全速左右來回開：用車子真正的速度算球會落在哪裡，要跟著車速補償到瞄準點上
            // ! 目標不能經過轉不到的地方：CR 型是正後方，車頭朝著籃框；SERVO 型（正前方 0.87）是右邊 50°，車尾朝著籃框
            // ! CR 型的增益用配合模擬砲台的
            hub.placeCar(123, 90, TurretConstants.kType == TurretConstants.Type.SERVO ? 0 : 180);
            if (TurretConstants.kType == TurretConstants.Type.CR) for (String[] gain : new String[][]{{"turretP", "1.6"}, {"turretD", "0.085"}, {"turretF", "0.05"}, {"turretV", "0.085"}}) LiveTune.set(gain[0], gain[1]);
            LiveTune.set("rpmOffset", "0");
            double sumIn = 0, steadyIn = 0, rpmAtSample = Flywheel.rpmForDistance(kShooters.get(0).distanceInches, kShooters.get(0).rpm, AimConstants.kBallFlightInches);
            int shots = 0, steady = 0;
            for (double from = physics.tSec, t; (t = physics.tSec - from) < 8.0; ) {
                driver.left_stick_x = t % 2.0 < 1.0 ? -1.0f : 1.0f;
                double vxBefore = physics.vx, vyBefore = physics.vy;
                stepHub(hub, hardware, driver, operator);
                double[] turret = view("turret"), tableInches = kShooters.get(0).distanceInches;
                AimTarget.RobotState truth = state(new Pose2d(physics.x, physics.y, physics.headingRad), physics.vx, physics.omega);
                truth.vyInPerSec = DistanceUnit.METER.toInches(physics.vy);
                double[] pivot = truth.pivot(turret[0], turret[1]);
                double rad = physics.headingRad + physics.turretAngleRad;
                double flightSec = AimConstants.kBallFlightSec * rpmAtSample / AimConstants.kBallFlightInches
                        * SwerveMath.clamp(turret[8], tableInches[0], tableInches[tableInches.length - 1]) / view("flywheel")[0];
                double missIn = Math.hypot(
                        pivot[0] + turret[8] * Math.cos(rad) + (truth.vxInPerSec - truth.omegaRadPerSec * (pivot[1] - truth.yInches)) * flightSec - turret[6],
                        pivot[1] + turret[8] * Math.sin(rad) + (truth.vyInPerSec + truth.omegaRadPerSec * (pivot[0] - truth.xInches)) * flightSec - turret[7]);
                if (t < 0.5) continue;
                sumIn += missIn;
                shots++;
                if (Math.hypot(physics.vx - vxBefore, physics.vy - vyBefore) < 0.01 && Math.hypot(physics.vx, physics.vy) > 1.0) { steadyIn += missIn; steady++; }
            }
            driver.left_stick_x = 0;
            check("全速左右來回：球的落點平均離瞄準點", sumIn / shots * 2.54, "cm", 0, 25);
            check("全速左右來回：定速時平均", steadyIn / Math.max(1, steady) * 2.54, "cm", 0, TurretConstants.kType == TurretConstants.Type.CR ? 12 : 8);

            // 10-3-2 按住 RT 時砲台轉到底、繞一大圈：繞的時候不能送球，繞完要自己接著送
            if (TurretConstants.kType == TurretConstants.Type.SERVO) {
                double[] goal = AimTarget.openingInHalf(blue ? Alliance.BLUE : Alliance.RED, 1);
                double goalDeg = Math.toDegrees(Math.atan2(goal[1] - 40, goal[0] - 100)), swungDeg = 0, fedOffDeg = 0;
                hub.placeCar(100, 40, goalDeg + 110);
                driver.right_trigger = 1;
                for (int i = 0; i < 200; i++) stepHub(hub, hardware, driver, operator);
                count("繞圈之前有在送球", physics.feeding);
                hub.placeCar(100, 40, goalDeg + 60);
                stepHub(hub, hardware, driver, operator);
                for (int i = 0; i < 200; i++) {
                    stepHub(hub, hardware, driver, operator);
                    double offDeg = Math.abs(Math.toDegrees(physics.turretServoRad - physics.turretAngleRad));
                    swungDeg = Math.max(swungDeg, offDeg);
                    if (physics.feeding) fedOffDeg = Math.max(fedOffDeg, offDeg);
                }
                check("砲台繞了", swungDeg, "°", 200, 400);
                check("繞圈時送球，砲台最多差", fedOffDeg, "°", 0, 45);
                count("繞完自己接著送球", physics.feeding);
            } else if (TurretConstants.kMaxAngleDeg - TurretConstants.kMinAngleDeg > 360) {
                // CR 型：車頭一直往右轉，砲台往左繞到超過上限再退一圈
                double[] goal = AimTarget.openingInHalf(blue ? Alliance.BLUE : Alliance.RED, 1);
                double goalDeg = Math.toDegrees(Math.atan2(goal[1] - 40, goal[0] - 100)), highDeg = 0, backDeg = 0;
                int fed = 0, swinging = 0;
                driver.right_trigger = 1;
                for (double deg = 0; deg <= 720 && backDeg < 270; deg += 60) {
                    hub.placeCar(100, 40, goalDeg - deg);
                    for (int i = 0; i < 200; i++) {
                        stepHub(hub, hardware, driver, operator);
                        double nowDeg = Math.toDegrees(physics.turretAngleRad);
                        highDeg = Math.max(highDeg, nowDeg);
                        if (highDeg < TurretConstants.kMaxAngleDeg - 60) continue;   // 還沒繞到上限
                        backDeg = Math.max(backDeg, highDeg - nowDeg);
                        if (highDeg - nowDeg < 45 || highDeg - nowDeg > 255) continue;
                        swinging++;
                        if (physics.feeding) fed++;
                    }
                }
                check("砲台繞到最遠", highDeg, "°", 360, TurretConstants.kMaxAngleDeg + 5);
                check("超過上限，退了", backDeg, "°", 290, 370);
                check("退圈途中有看到", swinging, "圈", 10, 200);
                check("退圈途中還在送球", fed, "圈", 0, 0);
                count("退完自己接著送球", physics.feeding);
                driver.right_trigger = 0;
                stepHub(hub, hardware, driver, operator);
            }

            // 10-4 亂給的不收
            int refused = 0;
            for (String[] bad : new String[][]{{"turretTrim", "NaN"}, {"沒有這個", "1"}, {"pose", "1,2"}, {"flywheelMode", "x"}}) {
                try {
                    LiveTune.set(bad[0], bad[1]);
                } catch (IllegalArgumentException e) {
                    refused++;
                }
            }
            check("亂給的值有擋下來", refused, "個", 4, 4);

            // 10-5 STOP 再 INIT 還記得
            LiveTune.set("shootPower", "0.5");
            LiveTune.set("rpmOffset", "500");
            LiveTune.set("turretTrim", "2");
            live(hub, hardware);
            stopHub(hub, hardware, driver, operator);
            count("停了之後網頁上的調整會收起來", !LiveTune.isOn() && LiveTune.snapshot() == null);
            hub.init(index);
            while (hub.isActive() && !hub.isReady()) stepHub(hub, hardware, driver, operator);
            live(hub, hardware);
            JSONObject values = LiveTune.snapshot().getJSONObject("values");
            count("重按 INIT 還記得左右修正、轉速、功率", values.getDouble("turretTrim") == 2 && values.getDouble("rpmOffset") == 500 && values.getDouble("shootPower") == 0.5);
            LiveTune.set("reset", null);
            live(hub, hardware);
            values = LiveTune.snapshot().getJSONObject("values");
            count("全部放回程式裡的值", values.getDouble("rpmOffset") == FlywheelConstants.kRpmOffset && values.getDouble("shootPower") == IntakeConstants.kShootFeederPower
                    && values.getDouble("turretTrim") == kShooters.get(0).turretAngleTrimDeg);
            stopHub(hub, hardware, driver, operator);
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    /** 實測記錄：拿已知答案的假資料，看算不算得回來 */
    private static void checkShotLog() {
        section("11. 實測記錄 ShotLog", "只量兩個距離，看中間補得對不對");
        // 11-1 拿 19153 實車量的表：只給最近、最遠兩筆，猜中間 8 筆；再多給中間一筆
        double[] realInches = {36, 37, 39, 42, 44, 48, 49, 50, 51, 61}, realRpm = {3375, 3375, 3375, 3380, 3380, 3390, 3530, 3470, 3480, 3670};
        ShotLog two = new ShotLog(newFolder());
        addFront(two, realInches[0], realRpm[0]);
        count("只有 1 筆不算", !two.fit().problem.isEmpty());
        addFront(two, realInches[9], realRpm[9]);
        check("實車的表：只用頭尾兩筆，中間平均差", guessError(realInches, realRpm), "RPM", 0, 45);
        check("實車的表：只用頭尾兩筆，中間最多差", worstGuess, "RPM", 0, 90);

        // 11-2 沒有空氣阻力的拋物線：兩筆就要完全一樣
        ShotLog.Fit fit;
        double[] exactInches = {36, 45, 55, 65, 80}, exactRpm = new double[5];
        for (int i = 0; i < 5; i++) exactRpm[i] = parabolaRpm(exactInches[i]);
        guessError(exactInches, exactRpm);
        check("拋物線：兩筆補出來的最多差", worstGuess, "RPM", 0, 5);

        // 11-2-1 推回去的角度與高度要跟算轉速時用的一樣；不合理的兩筆要講
        print("  這台車現在的表：" + ShotLog.physicsHint(kShooters.get(0).distanceInches, kShooters.get(0).rpm, AimConstants.kBallFlightSec));
        count("拋物線推回去的角度與高度", ShotLog.physicsHint(exactInches, exactRpm, Math.sqrt(2 * (AimConstants.kBallFlightInches - 15) / 386.1)).startsWith("推回去：出球約 45°，籃框比出口高 38 cm"));
        count("遠的轉速高得離譜，有說", ShotLog.physicsHint(new double[]{40, 80}, new double[]{3000, 6500}, 0.6).startsWith("!"));
        count("最近那筆太近，有說", ShotLog.physicsHint(new double[]{20, 80}, new double[]{parabolaRpm(20), parabolaRpm(80)}, 0.6).startsWith("!"));

        // 11-3 很近的兩筆併成一格；記錯的標出來；距離太接近不算
        addFront(two, 60, 3690);
        fit = two.fit();
        check("差 1 in 的兩筆併成一格", fit.tableInches.length, "格", 2, 2);
        check("併起來的轉速取平均", fit.tableRpm[1], "RPM", 3680, 3680);
        addFront(two, 48, 5000);
        try {
            JSONArray list = two.toJson("", two.fit()).getJSONArray("list");
            int doubted = 0;
            for (int i = 0; i < list.length(); i++) if (list.getJSONObject(i).getBoolean("doubt")) doubted++;
            count("記錯的那一筆有標出來，別的沒有", doubted == 1 && list.getJSONObject(3).getBoolean("doubt"));
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
        ShotLog near = new ShotLog(newFolder());
        for (int i = 0; i < 3; i++) addFront(near, 40 + i, 3000);
        count("距離都差不多：不算，有說原因", !near.fit().problem.isEmpty());

        // 11-4 同一個地方，在四個籃框記的距離要一樣
        double low = 1e9, high = 0;
        for (int i = 0; i < 4; i++) {
            ShotLog one = new ShotLog(newFolder());
            boolean red = i % 2 == 1, right = i >= 2;   // 紅方 = 藍方的另一邊轉 180°
            double x = 20, y = 40, deg = 30;
            if (right) { x = 144 - x; y = 118 - y; deg += 180; }
            if (red) { x = 144 - x; y = 144 - y; deg += 180; }
            one.add(red ? Alliance.RED : Alliance.BLUE, x < 72 ? -1 : 1, x, y, deg, 0, 0, 3000, 3000);
            one.add(red ? Alliance.RED : Alliance.BLUE, x < 72 ? -1 : 1, x < 72 ? 45 : 99, red ? 85 : 59, deg, 0, 0, 3000, 3000);
            double[] table = one.fit().tableInches;
            low = Math.min(low, table[table.length - 1]);
            high = Math.max(high, table[table.length - 1]);
        }
        check("同一個位置換到四個籃框，距離差", high - low, "in", 0, 0.11);

        // 11-6 雙砲台：A、B 的記錄分開，距離各自從自己的轉軸量
        java.io.File pair = newFolder();
        TurretConfig front = new TurretConfig("turn", 3.5, 0.0, 1.0, 0.5), back = new TurretConfig("turn2", -3.5, 0.0, 1.0, 0.5);
        String fileA = ShotLog.fileName(0, 2), fileB = ShotLog.fileName(1, 2);
        count("記錄檔的名字沒變，舊的記錄才讀得到", ShotLog.fileName(0, 1).equals("swerve_shots") && fileA.equals("swerve_shots_a") && fileB.equals("swerve_shots_b"));
        ShotLog a = new ShotLog(pair, fileA, front), b = new ShotLog(pair, fileB, back);
        addShotAt(a, 20, 20, 3000);
        addShotAt(b, 20, 20, 3200);
        addShotAt(b, 20, 40, 3300);
        count("A、B 各記各的，重開也是", new ShotLog(pair, fileA, front).size() == 1 && new ShotLog(pair, fileB, back).size() == 2);
        count("同一個車子位置，A、B 量到的距離不一樣", Math.abs(a.getShots().get(0).getDistanceCm() - b.getShots().get(0).getDistanceCm()) > 5);

        // 11-5 存檔：重開還在
        try {
            java.io.File folder = newFolder();
            ShotLog log = new ShotLog(folder);
            for (int i = 0; i < 4; i++) addShotAt(log, 20 + 5 * i, 20, 3000 + i);
            log.remove(2);
            count("刪掉一筆，重開也是少一筆", new ShotLog(folder).size() == 3);
            log.undo();
            count("復原之後，重開也回來了", new ShotLog(folder).size() == 4 && log.getShots().get(1).id == 2);
            Path file = folder.toPath().resolve("swerve_shots.csv");
            Files.writeString(file, Files.readString(file).replaceFirst("3001", "abc"));
            ShotLog broken = new ShotLog(folder);
            count("壞掉一行：其他三筆還在，原檔留著，有說明", broken.size() == 3 && !broken.getProblem().isEmpty() && folder.list().length >= 1);
            broken.clear();
            count("清空：重開是空的，舊檔改名留著", new ShotLog(folder).size() == 0 && folder.list().length >= 2);
        } catch (IOException e) {
            throw new IllegalStateException(e);
        }
    }

    private static double worstGuess;

    /** 只用頭尾兩筆，猜中間：回傳平均差，最多差放在 worstGuess */
    private static double guessError(double[] inches, double[] rpm) {
        ShotLog log = new ShotLog(newFolder());
        int last = inches.length - 1;
        addFront(log, inches[0], rpm[0]);
        addFront(log, inches[last], rpm[last]);
        double sum = 0;
        worstGuess = 0;
        try {
            JSONArray curve = log.toJson("", log.fit()).getJSONArray("curve");   // 網頁畫的就是車上查到的
            for (int i = 1; i < last; i++) {
                double at = (inches[i] - inches[0]) / (inches[last] - inches[0]) * (curve.length() - 1);
                int k = Math.min((int) at, curve.length() - 2);
                double a = curve.getJSONArray(k).getDouble(1), b = curve.getJSONArray(k + 1).getDouble(1), off = Math.abs(a + (at - k) * (b - a) - rpm[i]);
                sum += off * off;
                worstGuess = Math.max(worstGuess, off);
            }
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
        return Math.sqrt(sum / (last - 1));
    }

    /** 仰角 45°、籃框比出口高 15 in 的理想拋物線 */
    private static double parabolaRpm(double inches) {
        return 550 * inches / Math.sqrt(inches - 15);
    }

    /** 藍方左邊籃框正前方，砲台轉軸離開口 inches 遠 */
    private static void addFront(ShotLog log, double inches, double rpm) {
        log.add(Alliance.BLUE, -1, 55.5 - inches - TurretConstants.kTurrets[0].offsetXInches, 59, 0, 55.5, 59, rpm, rpm);
    }

    private static java.io.File newFolder() {
        try {
            return Files.createTempDirectory("shots").toFile();
        } catch (IOException e) {
            throw new IllegalStateException(e);
        }
    }

    private static void addShotAt(ShotLog log, double x, double y, double rpm) {
        log.add(Alliance.BLUE, -1, x, y, 0, 56, 60, rpm, rpm);
    }

    /** 整個流程在這台車的手動程式裡走一遍：手把 1 調轉速，其他用網頁的指令 */
    private static void checkShotTest() {
        section("12. 實測：手動程式裡從頭走一遍", "手把 1 調轉速，其他用網頁");
        RobotPhysics physics = new RobotPhysics();
        SimHardware hardware = new SimHardware(physics, 1);
        DriverHub hub = new DriverHub(physics, hardware, SwerveDesktopSim.kTeleStart);
        hub.resetPlace();
        Gamepad driver = new Gamepad(), operator = new Gamepad();
        try {
            hub.init(indexOf(hub, Swerve_TeleOp.class));
            while (hub.isActive() && !hub.isReady()) stepHub(hub, hardware, driver, operator);
            hub.start();
            live(hub, hardware);

            // 12-1 網頁開始、手把 1 十字鍵調轉速、網頁記下；手把 2 按了沒反應
            press(hub, hardware, driver, operator, () -> operator.y = true, () -> operator.y = false);
            count("手把 2 按 Y 沒有反應", value("testing") == 0);
            LiveTune.set("testing", "1");
            live(hub, hardware);
            count("網頁：開始實測", value("testing") == 1);
            hub.placeCar(24, 40, 0);
            for (int i = 0; i < 60; i++) live(hub, hardware);
            double rpm = value("testRpm"), trim = value("turretTrim");
            press(hub, hardware, driver, operator, () -> driver.dpad_up = true, () -> driver.dpad_up = false);
            press(hub, hardware, driver, operator, () -> driver.dpad_right = true, () -> driver.dpad_right = false);
            press(hub, hardware, driver, operator, () -> operator.dpad_up = true, () -> operator.dpad_up = false);
            check("手把 1 十字鍵 ↑、→ 各一次（手把 2 也按 ↑）：轉速加", value("testRpm") - rpm, "RPM", 150, 150);
            check("飛輪目標 = 設定的轉速，差", view("flywheel")[0] - value("testRpm"), "RPM", 0, 0);
            check("左右修正沒有跟著動", value("turretTrim") - trim, "°", 0, 0);
            LiveTune.set("shotAdd", "1");
            live(hub, hardware);
            JSONObject shots = LiveTune.describe().getJSONObject("shots"), one = shots.getJSONArray("list").getJSONObject(0);
            check("記下的車子位置差", Math.hypot(one.getDouble("x") - 24, one.getDouble("y") - 40), "in", 0, 0.5);
            count("記下的轉速就是現在設定的", one.getDouble("rpm") == value("testRpm"));

            // 12-2 網頁：同一組變數
            for (double[] spot : new double[][]{{20, 20, 3300}, {30, 90, 3100}, {15, 110, 3600}, {40, 30, 3000}}) {
                hub.placeCar(spot[0], spot[1], 0);
                LiveTune.set("testRpm", String.valueOf(spot[2]));
                for (int i = 0; i < 10; i++) live(hub, hardware);
                LiveTune.set("shotAdd", "1");
                live(hub, hardware);
            }
            shots = LiveTune.describe().getJSONObject("shots");
            count("網頁記了 4 筆，共 5 筆，算得出轉速表", shots.getJSONArray("list").length() == 5 && shots.getString("problem").isEmpty());
            LiveTune.set("shotRemove", "3");
            live(hub, hardware);
            LiveTune.set("shotUndo", "1");
            live(hub, hardware);
            double here = view("fit")[0];
            LiveTune.set("shotUse", "1");
            live(hub, hardware);
            count("用算出來的：轉速換成這裡該用的", value("testRpm") == Math.rint(here));
            count("刪掉再復原，還是 5 筆", LiveTune.describe().getJSONObject("shots").getJSONArray("list").length() == 5);

            // 12-3 開車時按記下：不收
            driver.left_stick_y = -1;
            for (int i = 0; i < 40; i++) stepHub(hub, hardware, driver, operator);
            LiveTune.set("shotAdd", "1");
            for (int i = 0; i < 3; i++) stepHub(hub, hardware, driver, operator);   // 收到、下一圈記
            shots = LiveTune.describe().getJSONObject("shots");
            count("車子在動時不記，有說原因", shots.getJSONArray("list").length() == 5 && shots.getString("note").startsWith("!"));
            driver.left_stick_y = 0;

            // 12-4 套用：離開實測，轉速照新的表
            hub.placeCar(20, 20, 0);
            LiveTune.set("shotApply", "1");
            for (int i = 0; i < 10; i++) live(hub, hardware);
            double want = view("fit")[0];
            count("套用後離開實測", value("testing") == 0);
            check("套用後的轉速，跟算出來的差", view("flywheel")[0] - want, "RPM", -2, 2);

            // 12-5 套用後開到別的位置：砲台真的轉過去對準，而且說得出「已套用、還沒裝到車上」
            count("車上回報：已套用、程式裡還不是這組", view("shotState")[0] == 1 && view("shotState")[1] == 0);
            double miss = 0;
            for (double[] spot : new double[][]{{20, 100, 0}, {40, 25, 120}, {120, 30, -60}, {110, 110, 200}}) {
                hub.placeCar(spot[0], spot[1], spot[2]);
                for (int i = 0; i < 60; i++) live(hub, hardware);
                double[] turret = view("turret"), pose = view("pose"), opening = view("goals");
                int half = spot[0] < 72 ? 0 : 2;
                double rad = Math.toRadians(pose[2]), pivotX = pose[0] + turret[0] * Math.cos(rad), pivotY = pose[1] + turret[0] * Math.sin(rad);
                double wantDeg = Math.toDegrees(Math.atan2(turret[7] - pivotY, turret[6] - pivotX)) - pose[2];
                miss = Math.max(miss, Math.abs(Math.toDegrees(SwerveMath.angleWrapRad(Math.toRadians(turret[2] - wantDeg)))));
                count("套用後瞄的是那一半的籃框，x=" + spot[0], Math.hypot(turret[6] - opening[half], turret[7] - opening[half + 1]) < 12);
            }
            check("套用後開到 4 個位置，砲台角度差", miss, "°", 0, 4);
            LiveTune.set("rpmOffset", "50");
            live(hub, hardware);
            count("套用後又加了轉速：不再說已套用", view("shotState")[0] == 0);

            // 12-6 重按 INIT：記錄還在
            stopHub(hub, hardware, driver, operator);
            hub.init(indexOf(hub, Swerve_TeleOp.class));
            while (hub.isActive() && !hub.isReady()) stepHub(hub, hardware, driver, operator);
            live(hub, hardware);
            count("重按 INIT，5 筆還在，沒有自己開始實測", LiveTune.describe().getJSONObject("shots").getJSONArray("list").length() == 5 && value("testing") == 0);
            LiveTune.set("shotReset", "1");
            LiveTune.set("reset", null);
            live(hub, hardware);

            // 12-7 不在實測時：十字鍵改成固定轉速，BACK 改回依距離，RB + 十字鍵改速度上限
            hub.start();
            live(hub, hardware);
            press(hub, hardware, driver, operator, () -> driver.dpad_up = true, () -> driver.dpad_up = false);
            count("十字鍵 ↑：改成固定轉速", value("flywheelMode") == 1);
            double before = view("flywheel")[0];
            press(hub, hardware, driver, operator, () -> driver.dpad_down = true, () -> driver.dpad_down = false);
            check("十字鍵 ↓：飛輪目標加", view("flywheel")[0] - before, "RPM", -100, -100);
            press(hub, hardware, driver, operator, () -> driver.dpad_left = true, () -> driver.dpad_left = false);
            check("再按 ←：總共加", view("flywheel")[0] - before, "RPM", -150, -150);
            press(hub, hardware, driver, operator, () -> driver.back = true, () -> driver.back = false);
            count("BACK：改回依距離", value("flywheelMode") == 0);
            double percent = value("drivePercent");
            driver.right_bumper = true;
            press(hub, hardware, driver, operator, () -> driver.dpad_left = true, () -> driver.dpad_left = false);
            driver.right_bumper = false;
            count("RB + ←：平移速度變慢，轉速不變", value("drivePercent") < percent && value("flywheelMode") == 0);
            stopHub(hub, hardware, driver, operator);
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    /** 按一下再放開 */
    private static void press(DriverHub hub, SimHardware hardware, Gamepad driver, Gamepad operator, Runnable down, Runnable up) throws JSONException {
        down.run();
        for (int i = 0; i < 3; i++) stepHub(hub, hardware, driver, operator);
        up.run();
        live(hub, hardware);
    }

    private static double value(String key) throws JSONException {
        return LiveTune.snapshot().getJSONObject("values").optDouble(key);
    }

    /** 有網頁在看的情況下跑一圈 */
    private static void live(DriverHub hub, SimHardware hardware) throws JSONException {
        LiveTune.snapshot();
        for (int i = 0; i < 3; i++) stepHub(hub, hardware, new Gamepad(), new Gamepad());
    }

    private static double[] view(String name) throws JSONException {
        JSONArray numbers = LiveTune.snapshot().getJSONObject("view").getJSONArray(name);
        double[] result = new double[numbers.length()];
        for (int i = 0; i < result.length; i++) result[i] = numbers.optDouble(i);
        return result;
    }

    private static void stopHub(DriverHub hub, SimHardware hardware, Gamepad driver, Gamepad operator) {
        hub.stop();
        while (hub.isActive()) stepHub(hub, hardware, driver, operator);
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

    /** 編碼器有雜訊、目標也抖 ±0.3°：轉過去停好之後，再看 5 秒 */
    private static void checkTurretStill(String name, double kP, double kD, double kF, double maxOffDeg) {
        checkTurretStill(name, kP, kD, kF, maxOffDeg, new RobotPhysics().turretBreakaway);
    }

    private static void checkTurretStill(String name, double kP, double kD, double kF, double maxOffDeg, double startPower) {
        RobotPhysics physics = new RobotPhysics();
        physics.turretBreakaway = startPower;
        SimHardware hardware = new SimHardware(physics, 3, kCrTurret);
        OpObject host = new TurretRig.Host();
        host.hardwareMap = hardware;
        Turret turret = new Turret(null, kCrTurret);
        host.RegisterBehavior(turret);
        turret.Init();
        turret.setGains(kP, kD, kF, 0);
        turret.Start();
        Random random = new Random(5);
        double shake = 0, worst = 0;
        for (double target : new double[]{-80, -40, -38, -36.2, 0, 80}) {
            double from = physics.tSec, first = Double.NaN, last = 0, travel = 0;
            while (physics.tSec < from + 7.5) {
                turret.turnToRobotAngle(target + 0.6 * random.nextDouble() - 0.3);
                turret.Loop();
                hardware.advance(0.012);
                if (physics.tSec < from + 2.5) continue;
                double deg = Math.toDegrees(physics.turretAngleRad);
                if (Double.isNaN(first)) first = last = deg;
                travel += Math.abs(deg - last);
                last = deg;
                worst = Math.max(worst, Math.abs(deg - target));
            }
            shake = Math.max(shake, travel - Math.abs(last - first));
        }
        check("停著瞄準（" + name + "）來回晃多少", shake, "°", 0, 0.2);
        check("停著瞄準（" + name + "）偏多少", worst, "°", 0, maxOffDeg);
    }

    /** 線不能被扯到：一直往同一邊轉、衝過 180°、編碼器斷線 */
    private static void checkTurretCable() {
        // 目標一直往左繞 4 圈
        for (double[] range : new double[][]{{-175, 175}, {-180, 180}}) {
            CableRig rig = new CableRig(range[0], range[1], 40);
            double low = 40, high = 40;
            for (double target = 40; target < 1480; target += 0.5) {
                rig.run(target, 0.012);
                low = Math.min(low, rig.deg());
                high = Math.max(high, rig.deg());
            }
            boolean measured = range[1] - range[0] < 360;
            String name = measured ? "目標往左繞 4 圈" : "還沒量兩端，目標往左繞 4 圈";
            check(name + "，最左", high, "°", 90, measured ? 175 : 210);
            check(name + "，最右", low, "°", measured ? -175 : -130, 0);
        }
        // 停在最左邊，被推過 180°：要往回轉，不能繼續往左
        CableRig pushed = new CableRig(-175, 175, 160);
        pushed.run(170, 1.0);
        pushed.physics.turretAngleRad = Math.toRadians(188);
        pushed.run(170, 1.0);
        check("被推到 188° 之後，轉回", pushed.deg(), "°", 167, 173);
        // 編碼器斷線：轉到一半、一開始就斷
        CableRig cut = new CableRig(-175, 175, -160);
        cut.run(150, 0.4);
        double from = cut.deg();
        cut.hardware.turretEncoderDead = true;
        cut.run(150, 5.0);
        check("轉到一半編碼器斷線，又轉了", Math.abs(cut.deg() - from), "°", 0, 175);
        CableRig dead = new CableRig(-175, 175, 0);
        dead.hardware.turretEncoderDead = true;
        dead.run(120, 10.0);
        check("一開始編碼器就斷線，總共轉了", Math.abs(dead.deg()), "°", 0, 175);
    }

    /** 兩端 ±540°：轉過 360° 不回頭，超過 540° 才退一整圈；換程式還記得繞了幾圈 */
    private static void checkTurretTurns() {
        for (int side : new int[]{-1, 1}) {
            String name = side < 0 ? "順時針" : "逆時針";
            Turret.forgetTurns();
            CableRig rig = new CableRig(-540, 540, 0);
            double far = 0, back = 0, trackOff = 0;
            for (double target = 0; target < 535; target += 0.5) {
                rig.run(side * target, 0.012);
                far = Math.max(far, side * rig.deg());
                back = Math.max(back, far - side * rig.deg());
                trackOff = Math.max(trackOff, Math.abs(side * rig.deg() - target));
            }
            check(name + "轉 0 → 535°，往回轉過", back, "°", 0, 1);
            check(name + "轉 0 → 535°，最多落後", trackOff, "°", 0, 8);
            rig.run(side * 535, 1.0);
            check(name + "轉到 535° 停在", side * rig.deg(), "°", 533, 537);
            rig.turret.turnToRobotAngle(side * 545);
            count(name + "超過 540°，還沒退完不可以說到了", !rig.turret.isAtTarget(20));
            // 退到一半時目標還在動，不可以又轉回去
            double low = 999;
            for (double target = 545; target > 530; target -= 0.1) {
                rig.run(side * target, 0.012);
                far = Math.max(far, side * rig.deg());
                low = Math.min(low, side * rig.deg());
            }
            rig.run(side * 530, 1.0);
            check(name + "超過 540° 退一圈，停在", side * rig.deg(), "°", 168, 172);
            check(name + "退一圈時衝過頭", 170 - Math.min(low, side * rig.deg()), "°", -5, 8);
            check(name + "整段最遠", far, "°", 533, 541);
            count(name + "退完就算到了", rig.turret.isAtTarget(3));

            // 調參用的累計角度：繞了一圈多也要真的轉回 0°，不是停在 360°
            for (double end = rig.physics.tSec + 3; rig.physics.tSec < end; rig.hardware.advance(0.012)) {
                if (rig.physics.tSec < end - 1.5) rig.turret.turnToTotalAngle(side * 450, 0);
                else rig.turret.turnToTotalAngle(0, 0);
                rig.turret.Loop();
            }
            check(name + "累計 450° 轉回 0°，停在", side * rig.deg(), "°", -2, 2);

            // 換程式：450° 停下來，新的程式要接著算
            for (double target = 0; target < 450; target += 1) rig.run(side * target, 0.012);
            rig.run(side * 450, 1.5);
            double before = side * rig.deg();
            rig.turret.Stop();
            Turret next = new Turret(null, new TurretConfig("turn", "turnEncoder", -1.5, 0.0, -1.0, 1.0, 0.0, -540.0, 540.0));
            OpObject host = new TurretRig.Host();
            host.hardwareMap = rig.hardware;
            host.RegisterBehavior(next);
            next.Init();
            check(name + "換程式前", before, "°", 448, 452);
            check(name + "換程式後，記得的角度", side * next.getAngleDeg(), "°", before - 2, before + 2);
        }
        // 目標到處亂跳也不能超出兩端
        Turret.forgetTurns();
        CableRig jump = new CableRig(-540, 540, 0);
        Random random = new Random(7);
        double far = 0, off = 0;
        for (int i = 0; i < 300; i++) {
            double target = 360 * random.nextDouble() - 180;
            for (int j = 0; j < 20; j++) {
                jump.run(target, 0.1);
                far = Math.max(far, Math.abs(jump.deg()));
            }
            off = Math.max(off, Math.abs(Math.IEEEremainder(jump.deg() - target, 360)));
        }
        check("目標亂跳 300 次，最遠", far, "°", 360, 545);
        check("目標亂跳 300 次，停下來最多差", off, "°", 0, 2);
        Turret.forgetTurns();
    }

    /** SERVO 型：角度修正、伺服全程、轉不到的角度，以及還沒轉到時不可以說到了 */
    private static void checkServoTurret() {
        TurretConfig config = new TurretConfig("turn", -1.5, 0.0, 1.0, 0.5);
        RobotPhysics physics = new RobotPhysics();
        SimHardware hardware = new SimHardware(physics, 1, config);
        OpObject host = new TurretRig.Host();
        host.hardwareMap = hardware;
        Turret turret = new Turret(null, config);
        host.RegisterBehavior(turret);
        turret.Init();
        turret.Start();
        DoubleUnaryOperator turnTo = deg -> {
            turret.turnToRobotAngle(deg);
            for (int i = 0; i < 100; i++) {
                turret.Loop();
                hardware.advance(0.012);
            }
            return Math.toDegrees(physics.turretAngleRad);
        };
        double plain = turnTo.applyAsDouble(60);
        check("SERVO 轉到 60°", plain, "°", 59.7, 60.3);
        turret.setAngleTrim(0.25);
        check("SERVO 修正 +0.25°，砲台多轉", turnTo.applyAsDouble(60) - plain, "°", 0.2, 0.3);
        turret.setAngleTrim(-5);
        check("SERVO 修正 -5°，砲台多轉", turnTo.applyAsDouble(60) - plain, "°", -5.3, -4.7);
        check("SERVO 修正後，顯示的角度還是目標", turret.getAngleDeg(), "°", 59.7, 60.3);
        turret.setAngleTrim(0);
        turret.setServoRange(TurretConstants.kServoRangeDeg / 1.1);
        check("SERVO 伺服全程少 10%，60° 轉到", turnTo.applyAsDouble(60), "°", 65.5, 66.5);
        turret.setServoRange(TurretConstants.kServoRangeDeg);

        // 還沒轉到就說到了，球會射歪
        turnTo.applyAsDouble(-60);
        turret.turnToRobotAngle(60);
        double off = Double.NaN;
        for (int i = 0; i < 200 && Double.isNaN(off); i++) {
            turret.Loop();
            if (turret.isAtTarget(3)) off = Math.abs(60 - Math.toDegrees(physics.turretAngleRad));
            hardware.advance(0.012);
        }
        check("SERVO 轉 120°，說到了的時候還差", off, "°", 0, 5);

        turret.setServoEnds(0.25, 0.75);
        double reach = 0.25 * TurretConstants.kServoRangeDeg / TurretConstants.kGearRatio;
        check("SERVO 目標超出兩端，停在", turnTo.applyAsDouble(reach + 20), "°", reach - 0.5, reach + 0.5);
        check("SERVO 目標超出兩端，車頭要轉", turret.getMissDeg(), "°", 19.9, 20.1);
        count("SERVO 目標超出兩端，不可以說到了", !turret.isAtTarget(3));
        turnTo.applyAsDouble(0);
        check("SERVO 轉得到時，車頭要轉", turret.getMissDeg(), "°", 0, 0);
    }

    /** 一座單獨的砲台 */
    private static final class CableRig {
        final RobotPhysics physics = new RobotPhysics();
        final SimHardware hardware = new SimHardware(physics, 1, kCrTurret);
        final Turret turret = new Turret(null, kCrTurret);

        CableRig(double minDeg, double maxDeg, double fromDeg) {
            OpObject host = new TurretRig.Host();
            host.hardwareMap = hardware;
            host.RegisterBehavior(turret);
            physics.turretAngleRad = Math.toRadians(fromDeg);
            turret.Init();
            turret.setGains(1.6, 0.085, 0.05, 0.085);
            turret.setRange(kCrTurret.encoderOffsetDeg, minDeg, maxDeg);
            turret.Start();
        }

        void run(double targetDeg, double sec) {
            for (double end = physics.tSec + sec - 1e-6; physics.tSec < end; ) {
                turret.turnToRobotAngle(targetDeg);
                turret.Loop();
                hardware.advance(0.012);
            }
        }

        double deg() {
            return Math.toDegrees(physics.turretAngleRad);
        }
    }

    private static void checkTurretMove(double minDeg, double maxDeg, double fromDeg, double toDeg, double expectedDeg) {
        RobotPhysics physics = new RobotPhysics();
        SimHardware hardware = new SimHardware(physics, 1, kCrTurret);
        OpObject host = new TurretRig.Host();
        host.hardwareMap = hardware;
        Turret turret = new Turret(null, kCrTurret);
        host.RegisterBehavior(turret);
        physics.turretAngleRad = Math.toRadians(fromDeg);
        turret.Init();
        turret.setGains(1.6, 0.085, 0.05, 0.085);
        turret.setRange(kCrTurret.encoderOffsetDeg, minDeg, maxDeg);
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

    /** 示意的砲台：從轉軸沿著砲管畫一條線，離目標最近多少 */
    private static void checkTurretRig(TurretConfig config, double xInches, double yInches) {
        TurretRig rig = new TurretRig(config, xInches, yInches);
        LongSupplier clock = SwerveModule.nanoClock;
        double[] sec = {0.0};
        SwerveModule.nanoClock = () -> (long) (sec[0] * 1e9) + 1_000_000_000L;
        double still = 0.0, moving = 0.0;
        for (; sec[0] < 12.0; sec[0] += 0.012) {
            double run = Math.max(0.0, sec[0] - 2.0);
            double turnRad = Math.toRadians(60) * Math.sin(1.5 * run), omega = run > 0 ? Math.toRadians(90) * Math.cos(1.5 * run) : 0.0;
            double speed = run > 0 ? 0.1 : 0.0;
            Pose2d robot = new Pose2d(0.5 + speed * run, 0.5, turnRad);
            rig.aimAt(new double[]{DistanceUnit.METER.toInches(1.5), DistanceUnit.METER.toInches(2.0), 0, 0}, state(robot, speed, omega));
            rig.step(0.012);
            double x = DistanceUnit.INCH.toMeters(xInches), y = DistanceUnit.INCH.toMeters(yInches);
            double pivotX = robot.getX() + x * Math.cos(turnRad) - y * Math.sin(turnRad);
            double pivotY = robot.getY() + x * Math.sin(turnRad) + y * Math.cos(turnRad);
            double aimRad = turnRad + Math.toRadians(rig.getAngleDeg());
            double missCm = 100 * Math.abs((1.5 - pivotX) * Math.sin(aimRad) - (2.0 - pivotY) * Math.cos(aimRad));
            if (sec[0] > 1.5 && run == 0.0) still = Math.max(still, missCm);
            if (run > 1.0) moving = Math.max(moving, missCm);
        }
        double startDeg = rig.getAngleDeg(), swingSec = 0.0;
        double toRad = Math.toRadians(startDeg > 0 ? startDeg - 180 : startDeg + 180), farIn = 2000;
        for (double t = 0.0; t < 1.5; t += 0.012, sec[0] += 0.012) {
            rig.aimAt(new double[]{farIn * Math.cos(toRad), farIn * Math.sin(toRad), 0, 0}, state(new Pose2d(0, 0, 0), 0.0, 0.0));
            rig.step(0.012);
            if (Math.abs(SwerveMath.angleWrapRad(Math.toRadians(rig.getAngleDeg()) - toRad)) > Math.toRadians(3)) swingSec = t + 0.012;
        }
        SwerveModule.nanoClock = clock;
        String name = String.format(Locale.US, "示意砲台 %s（前 %.1f、左 %.1f in）", config.type, xInches, yInches);
        check(name + " 停著瞄準偏", still, "cm", 0, 5);
        check(name + " 邊走邊轉偏", moving, "cm", 0, 12);
        check(name + " 轉 180° 花", swingSec, "s", 0, 0.5);
    }

    /** m、m/s → AimTarget 用的 in、in/s */
    private static AimTarget.RobotState state(Pose2d pose, double vxMps, double omegaRadPerSec) {
        AimTarget.RobotState robot = new AimTarget.RobotState();
        robot.xInches = DistanceUnit.METER.toInches(pose.getX());
        robot.yInches = DistanceUnit.METER.toInches(pose.getY());
        robot.headingRad = pose.getHeading();
        robot.vxInPerSec = DistanceUnit.METER.toInches(vxMps);
        robot.omegaRadPerSec = omegaRadPerSec;
        return robot;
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

    /** 補空白到指定寬度 */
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

    // 10-1 假設條件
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
            Arrays.fill(physics.servoFullPower, conditions.servoFullPower);
            physics.driveFrictionPower = conditions.friction;
            physics.driveStictionPower = conditions.friction * 4.0 / 3.0;
            physics.hubCoasts = conditions.hubCoasts;
            hardware = new SimHardware(physics, seed);
            swerve = new SwerveSubsystem(hardware);
            // ! 半速功率是「量這顆伺服」得到的，Constants 的是實車的；模擬伺服不一樣，要用模擬伺服自己的（250°/s = 全速的一半）
            // * 固定用預設伺服算：伺服變弱的情境不會跟著改，一樣要扛得住
            Conditions nominal = new Conditions();
            for (int i = 0; i < 4; i++) swerve.getModule(i).setTurnHalfSpeedPower((nominal.servoBreakaway + nominal.servoFullPower) / 2);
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
            swerve.setStartPushPower(OIConstants.kTeleMaxPushPower);
            do {
                if (physics.tSec >= nextStickSec) {
                    stickX = forward;
                    stickY = left;
                    stickTurn = turn;
                    nextStickSec = physics.tSec + kStickSec;
                }
                swerve.periodic();
                if (swerve.isPoseLost()) drive.resetHeadingHold();
                if (pressA) {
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
