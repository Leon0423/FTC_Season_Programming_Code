package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.drivetrains.Swerve;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.drivetrains.SwervePod;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.config.Config;

/**
 * Pedro Pathing 設定（Follower = 定位 Localizer + 底盤 Drivetrain + 演算法 Foresight）
 *
 *   支援 Swerve 與 Mecanum 雙底盤：於 config/Config.java 修改 Config.drivetrainType 即可切換。
 *   單位：Pedro 一律用「英寸 / rad」，跟 Swerve/Constants 的公尺不同。
 *
 * 檔案分區：
 *   1. 定位：Pinpoint（PinpointTuner 產生）
 *   2. 底盤：2-A Swerve / 2-B Mecanum
 *   3. 演算法：Foresight（Swerve / Mecanum 各自獨立，ForesightTuner 產生）
 *   4. 工廠方法：reset / createLocalizer / createDrivetrain / getActiveForesightConfig / create
 *   5. 電池電壓：讀取與補償倍率（整台機器共用同一份）
 *   6. 工具方法
 *   7. 內部類別：CompensatedSwerve
 */
public class Constants {

    // =====================================================================
    // 1. 定位：Pinpoint
    //    * 輪型、offset、方向都讀 Swerve/Constants.GyroConstants（跟 SwerveSubsystem 共用）
    //    TODO: 跑 PinpointTuner 後，把結果填回 GyroConstants 3-2-1，不要填在這裡
    // =====================================================================

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(GyroConstants.kPinpointName);
        c.podType.set(GyroConstants.kPinpointPodType);
        c.xPodOffset.set(GyroConstants.kPinpointXPodOffsetMm);
        c.yPodOffset.set(GyroConstants.kPinpointYPodOffsetMm);
        c.xPodDirection.set(GyroConstants.kPinpointXPodDirection);
        c.yPodDirection.set(GyroConstants.kPinpointYPodDirection);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        // ! offset 單位跟著 GyroConstants 用 mm；Pedro 其他距離仍是 in
        c.offsetUnits.set(DistanceUnit.MM);
    });

    // =====================================================================
    // 2-A. 底盤：Swerve（Config.drivetrainType == DrivetrainType.SWERVE）
    // =====================================================================

    // 模組位置 y 軸正負號（Pedro 的 pod offset y 往右為正，推導見 SwerveModulePod）
    // Driving Test 純旋轉時四輪若沒成切線 / 轉反，改成 +1.0
    public static final double kPodOffsetYSign = -1.0;

    // Swerve 底盤設定
    // ! 不要打開 voltageCompensation：Pedro 3.0.2 每圈會讀 4 次電壓（約多耗 12~20 ms），改由 CompensatedSwerve 補償
    public static SwerveConfig swerveConfig = new SwerveConfig(c -> {
        c.voltageCompensation.set(false);
        c.zeroPowerBehavior.set(SwerveConfig.ZeroPowerBehavior.IGNORE_ANGLE_CHANGES);
    });

    // =====================================================================
    // 2-B. 底盤：Mecanum（Config.drivetrainType == DrivetrainType.MECANUM）
    //      硬體名稱與馬達方向請依實體 Mecanum 底盤（Driving Test）調整
    // =====================================================================

    public static MecanumConfig mecanumConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(DriveConstants.kFrontLeftDriveMotorName);   // "lf"
        c.backLeftName.set(DriveConstants.kBackLeftDriveMotorName);     // "lb"
        c.frontRightName.set(DriveConstants.kFrontRightDriveMotorName); // "rf"
        c.backRightName.set(DriveConstants.kBackRightDriveMotorName);   // "rb"

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

        c.manualBrakeMode.set(true);
        c.powerThreshold.set(0.01);
    });

    // =====================================================================
    // 3. 演算法：Foresight（Swerve 與 Mecanum 獨立儲存，切換底盤互不覆蓋）
    //    以下皆為「能動就好」的保守預設值
    //    TODO: 跑 ForesightTuner 後，將結果貼到對應的 Config
    // =====================================================================

    /**
     * Swerve 專用 Foresight 參數
     * * 自動模式直接用這裡的數值；ForesightLiveConfig 只給 Test_8 即時調參用，不會覆蓋這裡
     */
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        c.forwardTranslational.set(Controller.proportional(0.1));
        c.strafeTranslational.set(Controller.proportional(0.1));

        c.coast.set(Controller.proportionalFeedforward(0.01));
        c.brake.set(Controller.proportionalFeedforward(0.01));

        c.headingFeedback.set(Controller.proportional(0.3));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.1, 0.0));

        c.linearBrakeCoefficients.set(Matrix.diag(0.1, 0.1));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.001, 0.001));

        c.maxAchievableForwardVelocity.set(60.0);   // in/s
        c.maxAchievableStrafeVelocity.set(60.0);    // in/s
        c.naturalForwardDeceleration.set(60.0);     // in/s²
        c.naturalStrafeDeceleration.set(60.0);
    });

    /** Mecanum 專用 Foresight 參數 */
    public static ForesightConfig mecanumForesightConfig = new ForesightConfig(c -> {
        c.forwardTranslational.set(Controller.proportional(0.1));
        c.strafeTranslational.set(Controller.proportional(0.1));

        c.coast.set(Controller.proportionalFeedforward(0.01));
        c.brake.set(Controller.proportionalFeedforward(0.01));

        c.headingFeedback.set(Controller.proportional(1.0));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.1, 0.0));

        c.linearBrakeCoefficients.set(Matrix.diag(0.1, 0.1));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.001, 0.001));

        c.maxAchievableForwardVelocity.set(50.0);   // in/s
        c.maxAchievableStrafeVelocity.set(40.0);    // in/s
        c.naturalForwardDeceleration.set(40.0);     // in/s²
        c.naturalStrafeDeceleration.set(35.0);
    });

    // =====================================================================
    // 4. 工廠方法（依 Config.drivetrainType 自動建立 Swerve 或 Mecanum）
    // =====================================================================

    private static Localizer activeLocalizer = null;
    private static SwerveModule[] activeSwerveModules = null;

    /**
     * 每個 OpMode 初始化時先呼叫：清掉上一個 OpMode 的硬體物件
     * ! static 會跨 OpMode 殘留；底盤停用或初始化失敗時，不清掉就會拿到上一場的模組
     */
    public static void reset(HardwareMap hardwareMap) {
        activeLocalizer = null;
        activeSwerveModules = null;
        initVoltageSensor(hardwareMap);
    }

    /** 取得目前建立的定位器（直驅模式只更新定位用） */
    public static Localizer getLocalizer() {
        return activeLocalizer;
    }

    /** 定位器：Pinpoint + 兩顆里程計輪（Swerve / Mecanum 共用） */
    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        activeLocalizer = new PinpointLocalizer(hardwareMap, localizerConfig);
        return activeLocalizer;
    }

    /** 依 Config.drivetrainType 建立對應的 Pedro Drivetrain */
    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        // ! Pedro 調校程式（Tuning.java）不經過 reset()，直接呼叫這裡，所以電壓感測器要在這裡再取一次
        initVoltageSensor(hardwareMap);

        // Bulk read 快取：若外部（OpObject）已設為 MANUAL 則保留，避免降回 AUTO 多讀
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            if (hub.getBulkCachingMode() == LynxModule.BulkCachingMode.OFF) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        }

        if (Config.drivetrainType == Config.DrivetrainType.MECANUM) {
            return createMecanumDrivetrain(hardwareMap);
        }
        return createSwerveDrivetrain(hardwareMap);
    }

    /** 取得目前建立的四顆 SwerveModule（順序：FL, FR, BL, BR）；不是 Swerve 底盤時為 null */
    public static SwerveModule[] getSwerveModules() {
        return activeSwerveModules;
    }

    /** 建立 Swerve 底盤（四顆 SwerveModule 包成 SwerveModulePod） */
    public static Drivetrain createSwerveDrivetrain(HardwareMap hardwareMap) {
        double halfBase = metersToInches(DriveConstants.kWheelBaseMeters / 2.0);   // 前後
        double halfTrack = metersToInches(DriveConstants.kTrackWidthMeters / 2.0); // 左右

        SwerveModule fl = new SwerveModule(hardwareMap, DriveConstants.kFrontLeftPod);
        SwerveModule fr = new SwerveModule(hardwareMap, DriveConstants.kFrontRightPod);
        SwerveModule bl = new SwerveModule(hardwareMap, DriveConstants.kBackLeftPod);
        SwerveModule br = new SwerveModule(hardwareMap, DriveConstants.kBackRightPod);
        activeSwerveModules = new SwerveModule[]{fl, fr, bl, br};

        SwerveModulePod frontLeft = new SwerveModulePod(fl, podOffset(+halfBase, +halfTrack));
        SwerveModulePod frontRight = new SwerveModulePod(fr, podOffset(+halfBase, -halfTrack));
        SwerveModulePod backLeft = new SwerveModulePod(bl, podOffset(-halfBase, +halfTrack));
        SwerveModulePod backRight = new SwerveModulePod(br, podOffset(-halfBase, -halfTrack));

        return new CompensatedSwerve(hardwareMap, frontLeft, frontRight, backLeft, backRight);
    }

    /** 建立 Mecanum 底盤（Pedro Pathing 原生 Mecanum） */
    public static Drivetrain createMecanumDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, mecanumConfig);
    }

    /** 取得目前底盤對應的 Foresight 參數 */
    public static ForesightConfig getActiveForesightConfig() {
        return (Config.drivetrainType == Config.DrivetrainType.MECANUM) ? mecanumForesightConfig : foresightConfig;
    }

    /** 完整 Follower：TeleOp 與 Auto 統一呼叫這個 */
    public static Follower create(HardwareMap hardwareMap) {
        reset(hardwareMap);
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap),
                new Foresight(getActiveForesightConfig()));
    }

    // =====================================================================
    // 5. 電池電壓
    // * 讀一次電壓是一筆獨立的 Lynx 指令（不在 bulk read 內），所以整台機器共用一份 500 ms 快取
    // =====================================================================

    private static final long kVoltageReadIntervalNanos = 500_000_000L;
    private static final double kMinVoltageScale = 0.5;
    private static final double kMaxVoltageScale = 1.35;

    private static VoltageSensor voltageSensor = null;
    private static double batteryVolts = DriveConstants.kNominalVoltageVolts;
    private static long lastVoltageReadNanos = 0L;

    private static void initVoltageSensor(HardwareMap hardwareMap) {
        voltageSensor = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next()
                : null;
        batteryVolts = DriveConstants.kNominalVoltageVolts;
        lastVoltageReadNanos = 0L;
    }

    /** 電池電壓（V，最多 500 ms 前的值）；沒有感測器時回傳標稱電壓 */
    public static double getBatteryVolts() {
        long now = System.nanoTime();
        if (voltageSensor != null
                && (lastVoltageReadNanos == 0L || now - lastVoltageReadNanos >= kVoltageReadIntervalNanos)) {
            lastVoltageReadNanos = now;
            double volts = voltageSensor.getVoltage();
            // 不合理的讀值就沿用上一次的
            if (volts > 6.0 && volts < 16.0) {
                batteryVolts = volts;
            }
        }
        return batteryVolts;
    }

    /**
     * 驅動功率補償倍率：電壓低於標稱 → 大於 1，高於標稱 → 小於 1（公式同 Pedro 內建補償）
     * ! 一定要在「四輪正規化之前」乘。之後才乘的話，快的輪子被夾在 1.0、慢的照樣放大，
     * ! 四輪比例改變 → 平移方向和旋轉都會偏掉
     */
    public static double getVoltageScale() {
        if (!DriveConstants.kVoltageCompensation) {
            return 1.0;
        }
        double volts = getBatteryVolts();
        double nominalVolts = DriveConstants.kNominalVoltageVolts;
        double friction = DriveConstants.kStaticFrictionCoefficient;
        double scale = nominalVolts * (1.0 - friction) / (volts - nominalVolts * nominalVolts / volts * friction);
        return Math.max(kMinVoltageScale, Math.min(kMaxVoltageScale, scale));
    }

    // =====================================================================
    // 6. 工具方法
    // =====================================================================

    /** 公尺 → 英寸 */
    private static double metersToInches(double meters) {
        return meters / 0.0254;
    }

    /**
     * 模組位置（輸入用我們的慣例：往前 / 往左，單位 in）→ Pedro pod offset
     */
    private static Vector2D podOffset(double forwardIn, double leftIn) {
        return Vector2D.cartesian(forwardIn, kPodOffsetYSign * leftIn);
    }

    // =====================================================================
    // 7. 內部類別
    // =====================================================================

    /** Pedro 的 Swerve + 電壓補償：整組底盤指令乘同一個倍率，再交給 Pedro 算四輪與正規化 */
    private static final class CompensatedSwerve extends Swerve {
        CompensatedSwerve(HardwareMap hardwareMap, SwervePod... pods) {
            super(hardwareMap, swerveConfig, pods);
        }

        @Override
        public void applyDrive(DrivePowers powers) {
            // 7-1 平移先夾到 1.0（跟 Pedro 的 computePodPowers 相同，只是提早做）
            double magnitude = Math.hypot(powers.forward(), powers.strafe());
            double clip = (magnitude > 1.0) ? 1.0 / magnitude : 1.0;
            double translation = magnitude * clip;

            // 7-2 倍率上限取「平移剛好到 1.0」
            // ! Pedro 只夾平移、不夾旋轉；放大後平移超過 1.0 會被單獨截掉，平移 / 旋轉的比例就變了
            double scale = getVoltageScale();
            if (translation * scale > 1.0) {
                scale = 1.0 / translation;
            }
            super.applyDrive(new DrivePowers(powers.forward() * clip * scale,
                    powers.strafe() * clip * scale, powers.turn() * scale));
        }
    }
}
