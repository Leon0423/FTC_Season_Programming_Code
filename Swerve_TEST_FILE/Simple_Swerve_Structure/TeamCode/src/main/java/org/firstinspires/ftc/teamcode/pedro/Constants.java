package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Swerve;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;

/**
 * Pedro Pathing 設定（Follower = 定位 Localizer + 底盤 Drivetrain + 演算法 Foresight）
 *
 *   單位：Pedro 一律用「英寸 / rad」，跟 Swerve/Constants 的公尺不同。
 *   ⚠ 自動 OpMode 裡不要再建 SwerveSubsystem：它會搶 Pinpoint 並 resetPosAndIMU()。
 *
 * 檔案分區：
 *   1. 定位：Pinpoint（PinpointTuner 產生）
 *   2. 底盤：Swerve（模組位置、SwerveConfig）
 *   3. 演算法：Foresight（ForesightTuner 產生）
 *   4. 工廠方法：createLocalizer / createDrivetrain / create
 *   5. 工具方法
 */
public class Constants {

    // =====================================================================
    // 1. 定位：Pinpoint
    //    TODO: 跑 PinpointTuner 後，把產生的程式碼貼過來取代下面的值
    // =====================================================================

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");                                              // 要跟 Robot Configuration 一致
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD); // TODO: 實際輪型
        c.xPodOffset.set(0.0);                                               // TODO: Tuner 結果
        c.yPodOffset.set(0.0);                                               // TODO: Tuner 結果
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD); // TODO: Tuner 結果
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD); // TODO: Tuner 結果
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // =====================================================================
    // 2. 底盤：Swerve
    // =====================================================================

    // 2-1 模組位置 y 軸正負號（Pedro 的 pod offset y 往右為正，推導見 SwerveModulePod）
    //     Driving Test 純旋轉時四輪若沒成切線 / 轉反，改成 +1.0
    public static final double kPodOffsetYSign = -1.0;

    // 2-2 Swerve 底盤設定
    public static SwerveConfig swerveConfig = new SwerveConfig(c -> {
        c.voltageCompensation.set(true);
        c.zeroPowerBehavior.set(SwerveConfig.ZeroPowerBehavior.IGNORE_ANGLE_CHANGES);
    });

    // =====================================================================
    // 3. 演算法：Foresight
    //    以下全部是「能動就好」的保守預設值
    //    TODO: 跑 ForesightTuner 後，把產生的程式碼整段貼過來取代
    // =====================================================================

    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        c.forwardTranslational.set(Controller.proportional(0.1));
        c.strafeTranslational.set(Controller.proportional(0.1));

        c.coast.set(Controller.proportionalFeedforward(0.01));
        c.brake.set(Controller.proportionalFeedforward(0.01));

        c.headingFeedback.set(Controller.proportional(1.0));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.1, 0.0));

        c.linearBrakeCoefficients.set(Matrix.diag(0.1, 0.1));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.001, 0.001));

        c.maxAchievableForwardVelocity.set(40.0);   // in/s
        c.maxAchievableStrafeVelocity.set(40.0);    // in/s
        c.naturalForwardDeceleration.set(40.0);     // in/s²（Tuner 回傳絕對值，正數）
        c.naturalStrafeDeceleration.set(40.0);
    });

    // =====================================================================
    // 4. 工廠方法
    // =====================================================================

    /** 定位器：Pinpoint + 兩顆里程計輪 */
    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    /** 底盤：四顆自己的 SwerveModule 包成 SwerveModulePod，交給 Pedro 的 Swerve */
    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        // 4-1 Bulk read 自動快取（跟 SwerveSubsystem 一樣）
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // 4-2 模組到中心的距離 (in)
        double halfBase = metersToInches(DriveConstants.kWheelBaseMeters / 2.0);   // 前後
        double halfTrack = metersToInches(DriveConstants.kTrackWidthMeters / 2.0); // 左右

        // 4-3 建立四顆 pod（順序 FL, FR, BL, BR；左邊 left = +halfTrack）
        SwerveModulePod frontLeft = new SwerveModulePod(new SwerveModule(hardwareMap,
                DriveConstants.kFrontLeftDriveMotorName,
                DriveConstants.kFrontLeftTurnServoName,
                DriveConstants.kFrontLeftTurnEncoderName,
                DriveConstants.kFrontLeftDriveMotorReversed,
                DriveConstants.kFrontLeftTurnServoReversed,
                DriveConstants.kFrontLeftAbsoluteEncoderReversed,
                DriveConstants.kFrontLeftAbsoluteEncoderOffsetRad),
                podOffset(+halfBase, +halfTrack));

        SwerveModulePod frontRight = new SwerveModulePod(new SwerveModule(hardwareMap,
                DriveConstants.kFrontRightDriveMotorName,
                DriveConstants.kFrontRightTurnServoName,
                DriveConstants.kFrontRightTurnEncoderName,
                DriveConstants.kFrontRightDriveMotorReversed,
                DriveConstants.kFrontRightTurnServoReversed,
                DriveConstants.kFrontRightAbsoluteEncoderReversed,
                DriveConstants.kFrontRightAbsoluteEncoderOffsetRad),
                podOffset(+halfBase, -halfTrack));

        SwerveModulePod backLeft = new SwerveModulePod(new SwerveModule(hardwareMap,
                DriveConstants.kBackLeftDriveMotorName,
                DriveConstants.kBackLeftTurnServoName,
                DriveConstants.kBackLeftTurnEncoderName,
                DriveConstants.kBackLeftDriveMotorReversed,
                DriveConstants.kBackLeftTurnServoReversed,
                DriveConstants.kBackLeftAbsoluteEncoderReversed,
                DriveConstants.kBackLeftAbsoluteEncoderOffsetRad),
                podOffset(-halfBase, +halfTrack));

        SwerveModulePod backRight = new SwerveModulePod(new SwerveModule(hardwareMap,
                DriveConstants.kBackRightDriveMotorName,
                DriveConstants.kBackRightTurnServoName,
                DriveConstants.kBackRightTurnEncoderName,
                DriveConstants.kBackRightDriveMotorReversed,
                DriveConstants.kBackRightTurnServoReversed,
                DriveConstants.kBackRightAbsoluteEncoderReversed,
                DriveConstants.kBackRightAbsoluteEncoderOffsetRad),
                podOffset(-halfBase, -halfTrack));

        // 4-4 交給 Pedro 的 Swerve
        return new Swerve(hardwareMap, swerveConfig, frontLeft, frontRight, backLeft, backRight);
    }

    /** 完整 Follower：自動 OpMode 用這個 */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap),
                new Foresight(foresightConfig));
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
