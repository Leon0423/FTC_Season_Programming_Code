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
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;

/**
 * Pedro Pathing 設定：Follower = 定位 Localizer + 底盤 Drivetrain + 演算法 Foresight
 *
 * 單位：Pedro 一律用 in / rad，跟 Swerve/Constants 的公尺不同
 * ! 自動 OpMode 裡不要再建 SwerveSubsystem：它會搶 Pinpoint，並把位置改成 TeleOp 起始位置
 *
 * 檔案分區：
 *   1. 定位：Pinpoint
 *   2. 底盤：Swerve
 *   3. 演算法：Foresight
 *   4. 工廠方法
 *   5. 工具方法
 */
public class Constants {

    // =====================================================================
    // 1. 定位：Pinpoint
    // =====================================================================

    // 1-1 輪型、offset、方向都讀 Swerve/Constants.GyroConstants（跟 SwerveSubsystem 共用）
    // ! PinpointTuner 產生的 offset 單位是 in，GyroConstants 是 mm，抄寫時要 × 25.4
    // TODO: 跑 PinpointTuner 後，把結果填回 GyroConstants 3-2，不要填在這裡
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
    // 2. 底盤：Swerve
    // =====================================================================

    // 2-1 模組位置 y 軸正負號（Pedro 的 pod offset y 往右為正，推導見 SwerveModulePod）
    //   Driving Test 純旋轉時四輪若沒成切線 / 轉反，改成 +1.0
    public static final double kPodOffsetYSign = -1.0;

    // 2-2 Swerve 底盤設定
    // 電壓補償改由 VoltageCompensatedDrivetrain 處理（每圈只讀一次電壓），Pedro 內建的要關掉
    // ! 不要改回 true：會補償兩次，VoltageCompensatedDrivetrain 建構時也會直接報錯
    public static SwerveConfig swerveConfig = new SwerveConfig(c -> {
        c.voltageCompensation.set(false);
        c.zeroPowerBehavior.set(SwerveConfig.ZeroPowerBehavior.IGNORE_ANGLE_CHANGES);
    });

    // =====================================================================
    // 3. 演算法：Foresight
    // =====================================================================

    // 3-1 以下全部是「能動就好」的保守預設值
    // TODO: 跑 ForesightTuner 後，把產生的程式碼整段貼過來取代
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

        // 3-2 減速上限 = 自然減速度（in/s²）
        // * 官方 swerve 建議：負功率煞車對 swerve 太猛會震盪，限制規劃減速度不超過自然滑停
        // ! 必須放在 naturalForwardDeceleration 設定之後，get() 才讀得到值；貼上 Tuner 結果時保留這行
        c.maxDecelerationConstraint.set(c.naturalForwardDeceleration.get());
    });

    // =====================================================================
    // 4. 工廠方法
    // =====================================================================

    /** 定位器：Pinpoint + 兩顆里程計輪 */
    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    /** 底盤：四顆自己的 SwerveModule 包成 SwerveModulePod，交給 Pedro 的 Swerve，再包電壓補償 */
    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        // 4-1 Bulk read 自動快取（跟 SwerveSubsystem 一樣）
        SwerveSubsystem.enableBulkRead(hardwareMap);

        // 4-2 模組到中心的距離 (in)
        double halfBase = metersToInches(DriveConstants.kWheelBaseMeters / 2.0);    // 前後
        double halfTrack = metersToInches(DriveConstants.kTrackWidthMeters / 2.0);  // 左右

        // 4-3 建立四顆 pod（順序 FL, FR, BL, BR；左邊 left = +halfTrack）
        SwerveModulePod frontLeft = new SwerveModulePod(new SwerveModule(hardwareMap, DriveConstants.kFrontLeftPod),
                podOffset(+halfBase, +halfTrack));

        SwerveModulePod frontRight = new SwerveModulePod(new SwerveModule(hardwareMap, DriveConstants.kFrontRightPod),
                podOffset(+halfBase, -halfTrack));

        SwerveModulePod backLeft = new SwerveModulePod(new SwerveModule(hardwareMap, DriveConstants.kBackLeftPod),
                podOffset(-halfBase, +halfTrack));

        SwerveModulePod backRight = new SwerveModulePod(new SwerveModule(hardwareMap, DriveConstants.kBackRightPod),
                podOffset(-halfBase, -halfTrack));

        // 4-4 交給 Pedro 的 Swerve，外面再包一層電壓補償（每圈只讀一次電壓）
        Swerve swerve = new Swerve(hardwareMap, swerveConfig, frontLeft, frontRight, backLeft, backRight);
        return new VoltageCompensatedDrivetrain(hardwareMap, swerve, swerveConfig);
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

    /** 模組位置（我們的慣例：往前 / 往左，單位 in）→ Pedro pod offset */
    private static Vector2D podOffset(double forwardIn, double leftIn) {
        return Vector2D.cartesian(forwardIn, kPodOffsetYSign * leftIn);
    }
}
