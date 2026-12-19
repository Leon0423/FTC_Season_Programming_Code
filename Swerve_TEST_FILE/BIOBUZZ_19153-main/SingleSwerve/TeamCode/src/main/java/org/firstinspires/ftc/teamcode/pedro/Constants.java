package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.drivetrains.Swerve;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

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
 *   4. 工廠方法：createLocalizer / createDrivetrain / getActiveForesightConfig / create
 *   5. 工具方法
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
    // 注意：Pedro 3.0.2 的 Swerve.applyDrive() 若開啟 voltageCompensation，每圈會在 4 顆輪迴圈內呼叫 4 次未快取的
    // voltageSensor.getVoltage()（約多耗 12~20 ms/loop）。因此改為關閉 Pedro 內建補償，改由 SwerveModulePod 進行 500ms 快取補償。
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

    /** Swerve 專用 Foresight 參數 */
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
            c.forwardTranslational.set(Controller.proportional(0.1));
            c.strafeTranslational.set(Controller.proportional(0.1));
    
            c.coast.set(Controller.proportionalFeedforward(1));
            c.brake.set(Controller.proportionalFeedforward(0.1));
    
            c.headingFeedback.set(Controller.proportional(1));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.1, 0));
    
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

    private static SwerveModule[] activeSwerveModules = null;

    /** 取得目前建立的四顆 SwerveModule（順序：FL, FR, BL, BR） */
    public static SwerveModule[] getSwerveModules() {
        return activeSwerveModules;
    }

    /** 建立 Swerve 底盤（四顆 SwerveModule 包成 SwerveModulePod） */
    public static Drivetrain createSwerveDrivetrain(HardwareMap hardwareMap) {
        double halfBase = metersToInches(DriveConstants.kWheelBaseMeters / 2.0);   // 前後
        double halfTrack = metersToInches(DriveConstants.kTrackWidthMeters / 2.0); // 左右

        SwerveModulePod.initVoltageCache(hardwareMap);

        SwerveModule fl = new SwerveModule(hardwareMap, DriveConstants.kFrontLeftPod);
        SwerveModule fr = new SwerveModule(hardwareMap, DriveConstants.kFrontRightPod);
        SwerveModule bl = new SwerveModule(hardwareMap, DriveConstants.kBackLeftPod);
        SwerveModule br = new SwerveModule(hardwareMap, DriveConstants.kBackRightPod);
        activeSwerveModules = new SwerveModule[]{fl, fr, bl, br};

        SwerveModulePod frontLeft = new SwerveModulePod(fl, podOffset(+halfBase, +halfTrack));
        SwerveModulePod frontRight = new SwerveModulePod(fr, podOffset(+halfBase, -halfTrack));
        SwerveModulePod backLeft = new SwerveModulePod(bl, podOffset(-halfBase, +halfTrack));
        SwerveModulePod backRight = new SwerveModulePod(br, podOffset(-halfBase, -halfTrack));

        return new Swerve(hardwareMap, swerveConfig, frontLeft, frontRight, backLeft, backRight);
    }

    /** 建立 Mecanum 底盤（Pedro Pathing 原生 Mecanum） */
    public static Drivetrain createMecanumDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, mecanumConfig);
    }

    /** 取得目前底盤對應的 Foresight 參數 */
    public static ForesightConfig getActiveForesightConfig() {
        if (Config.drivetrainType == Config.DrivetrainType.MECANUM) {
            return mecanumForesightConfig;
        }
        ForesightLiveConfig.syncIfChanged(foresightConfig);
        return foresightConfig;
    }

    /** 完整 Follower：TeleOp 與 Auto 統一呼叫這個 */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap),
                new Foresight(getActiveForesightConfig()));
    }

    // =====================================================================
    // 5. 工具方法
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
}
