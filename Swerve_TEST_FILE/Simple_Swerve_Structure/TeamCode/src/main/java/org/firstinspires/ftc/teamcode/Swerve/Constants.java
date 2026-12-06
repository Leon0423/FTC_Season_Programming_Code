package org.firstinspires.ftc.teamcode.Swerve;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Translation2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.trajectory.TrapezoidProfile;

/**
 * Swerve 常數
 *
 * 檔案分區：
 *   1. ModuleConstants：單一模組（驅動 / 轉向）
 *   2. DriveConstants：底盤尺寸、硬體名稱、各模組設定
 *   3. GyroConstants：陀螺儀（Pinpoint / IMU）
 *   4. AutoConstants：自動模式（速度上限、位置 P 控制）
 *   5. OIConstants：操作介面（搖桿死區）
 *
 * 座標系：+x 往前、+y 往左、逆時針為正，角度單位一律 rad。
 */
public class Constants {

    // =====================================================================
    // 1. ModuleConstants：單一模組
    // =====================================================================

    public static final class ModuleConstants {
        // 1-1 驅動馬達
        public static final double kWheelDiameterMeters = 0.050;          // TODO: 實際輪徑
        public static final double kDriveMotorTicksPerRev = 28.0;         // goBILDA/REV 馬達軸 encoder ticks
        public static final double kDriveGearRatio = 1.0 / 7.5;           // TODO: 輪子轉數 / 馬達轉數
        public static final double kDriveTicks2Meter =
                (1.0 / kDriveMotorTicksPerRev) * kDriveGearRatio * Math.PI * kWheelDiameterMeters;

        // 1-2 轉向伺服 + 類比絕對編碼器
        public static final double kPTurning = 0.15;                      // TODO: 調整
        public static final double kITurning = 0.0;
        public static final double kDTurning = 0.0;
        public static final double kTurningDeadbandRad = Math.toRadians(1.0);

        // 1-3 硬體快取（參考 SolversLib MotorEx / CRServoEx）：
        //     新功率跟上次寫入的差距小於此值就不寫入硬體，減少每個 loop 的 I2C/USB 寫入時間
        public static final double kDriveCachingTolerance = 0.005;        // TODO: 調整
        public static final double kTurnCachingTolerance = 0.005;         // TODO: 調整
    }

    // =====================================================================
    // 2. DriveConstants：底盤
    // =====================================================================

    public static final class DriveConstants {
        // 2-1 速度上限
        //     理論最高速 = 馬達空轉 RPM / 60 × 齒輪比 × π × 輪徑
        //     6000 RPM 裸馬達：6000/60 × (1/7.5) × π × 0.050 ≈ 2.09 m/s
        //     這個值代表「power 1.0 對應幾 m/s」，設太大會讓速度指令換算出來的 power 變很小
        public static final double kMotorFreeSpeedRpm = 6000.0;            // TODO: 確認馬達空轉轉速
        public static final double kPhysicalMaxSpeedMetersPerSecond =
                kMotorFreeSpeedRpm / 60.0 * ModuleConstants.kDriveGearRatio
                        * Math.PI * ModuleConstants.kWheelDiameterMeters;

        // 2-2 底盤尺寸（輪子中心到輪子中心）
        public static final double kTrackWidthMeters = 0.1310 * 2;            // TODO: 左右輪距(m)
        public static final double kWheelBaseMeters = 0.1125 * 2;             // TODO: 前後輪距(m)

        // 2-2-1 各模組相對機器人中心的位置（SolversLib SwerveDriveKinematics，順序：FL, FR, BL, BR）
        public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
                new Translation2d(+kWheelBaseMeters / 2, +kTrackWidthMeters / 2),  // FL
                new Translation2d(+kWheelBaseMeters / 2, -kTrackWidthMeters / 2),  // FR
                new Translation2d(-kWheelBaseMeters / 2, +kTrackWidthMeters / 2),  // BL
                new Translation2d(-kWheelBaseMeters / 2, -kTrackWidthMeters / 2)); // BR

        // 2-2-2 最大旋轉角速度 (rad/s)：輪子全速繞著中心轉時，角速度 = 線速度 / 輪子到中心距離
        //       （要寫在底盤尺寸之後，Java 不允許往後引用 static final）
        public static final double kDriveBaseRadiusMeters =
                Math.hypot(kWheelBaseMeters / 2, kTrackWidthMeters / 2);
        public static final double kPhysicalMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxSpeedMetersPerSecond / kDriveBaseRadiusMeters;     // TODO: 實測

        // 2-3 硬體名稱（要跟 Robot Configuration 一致）
        // TODO: 換成實際的 Robot Configuration 名稱
        public static final String kFrontLeftDriveMotorName = "lf";
        public static final String kFrontLeftTurnServoName = "lfTurn";
        public static final String kFrontLeftTurnEncoderName = "lfTurnEncoder";

        public static final String kFrontRightDriveMotorName = "rf";
        public static final String kFrontRightTurnServoName = "rfTurn";
        public static final String kFrontRightTurnEncoderName = "rfTurnEncoder";

        public static final String kBackLeftDriveMotorName = "lb";
        public static final String kBackLeftTurnServoName = "lbTurn";
        public static final String kBackLeftTurnEncoderName = "lbTurnEncoder";

        public static final String kBackRightDriveMotorName = "rb";
        public static final String kBackRightTurnServoName = "rbTurn";
        public static final String kBackRightTurnEncoderName = "rbTurnEncoder";

        // 2-4 方向反轉
        public static final boolean kFrontLeftDriveMotorReversed = true;
        public static final boolean kFrontRightDriveMotorReversed = false;
        public static final boolean kBackLeftDriveMotorReversed = true;
        public static final boolean kBackRightDriveMotorReversed = false;

        // 2-4-1 轉向角度慣例：從上往下看，逆時針（CCW）= 正角度
        //       這台車的編碼器原本是順時針為正，所以伺服和編碼器一起反轉
        //       編碼器反轉時伺服也必須一起反轉，不然 PID 回授方向相反會一直轉
        public static final boolean kSteeringSensorsMirrored = true;

        public static final boolean kFrontLeftTurnServoReversed = kSteeringSensorsMirrored;
        public static final boolean kFrontRightTurnServoReversed = kSteeringSensorsMirrored;
        public static final boolean kBackLeftTurnServoReversed = kSteeringSensorsMirrored;
        public static final boolean kBackRightTurnServoReversed = kSteeringSensorsMirrored;

        public static final boolean kFrontLeftAbsoluteEncoderReversed = kSteeringSensorsMirrored;
        public static final boolean kFrontRightAbsoluteEncoderReversed = kSteeringSensorsMirrored;
        public static final boolean kBackLeftAbsoluteEncoderReversed = kSteeringSensorsMirrored;
        public static final boolean kBackRightAbsoluteEncoderReversed = kSteeringSensorsMirrored;

        // 2-5 絕對編碼器零點偏移 (rad)：輪子朝正前方時讀到的角度
        public static final double kFrontLeftAbsoluteEncoderOffsetRad = 0.0;   // TODO: 校正
        public static final double kFrontRightAbsoluteEncoderOffsetRad = 0.0;  // TODO: 校正
        public static final double kBackLeftAbsoluteEncoderOffsetRad = 0.0;    // TODO: 校正
        public static final double kBackRightAbsoluteEncoderOffsetRad = 0.0;   // TODO: 校正

        // 2-6 TeleOp 手動駕駛上限（給 SwerveJoystickCmd 用）
        public static final double kTeleDriveMaxSpeedMetersPerSecond =
                kPhysicalMaxSpeedMetersPerSecond * 0.8;                        // TODO: 調整
        public static final double kTeleDriveMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxAngularSpeedRadiansPerSecond * 0.5;                // TODO: 調整
        public static final double kTeleDriveMaxAccelerationUnitsPerSecond = 4.0;        // 搖桿值每秒最多變化量
        public static final double kTeleDriveMaxAngularAccelerationUnitsPerSecond = 4.0; // 同上，旋轉用
    }

    // =====================================================================
    // 3. GyroConstants：陀螺儀
    // =====================================================================

    public static final class GyroConstants {
        // 3-1 選擇：true = 先用 Pinpoint，找不到才改用 IMU；false = 只用 IMU
        public static final boolean kUsePinpoint = true;

        // 3-2 硬體名稱
        public static final String kPinpointName = "pinpoint";             // TODO: Robot Configuration 名稱
        public static final String kImuName = "imu";

        // 3-3 Control Hub 安裝方向（只有用 IMU 時才會用到）
        public static final RevHubOrientationOnRobot.LogoFacingDirection kHubLogoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;        // TODO: 實際方向
        public static final RevHubOrientationOnRobot.UsbFacingDirection kHubUsbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;       // TODO: 實際方向
    }

    // =====================================================================
    // 4. AutoConstants：自動模式
    // =====================================================================

    public static final class AutoConstants {
        // 4-1 速度上限（從底盤物理上限打折）
        public static final double kMaxSpeedMetersPerSecond =
                DriveConstants.kPhysicalMaxSpeedMetersPerSecond * 0.5;         // TODO: 調整
        public static final double kMaxAngularSpeedRadiansPerSecond =
                DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond * 0.3; // TODO: 調整

        // 4-2 加速度上限
        public static final double kMaxAccelerationMetersPerSecondSquared = 1.0;        // TODO: 調整
        public static final double kMaxAngularAccelerationRadiansPerSecondSquared = Math.PI; // TODO: 調整

        // 4-3 位置 P 控制：誤差 (m 或 rad) × P = 修正速度 (m/s 或 rad/s)
        public static final double kPXController = 1.5;                    // TODO: 調整
        public static final double kPYController = 1.5;                    // TODO: 調整
        public static final double kPThetaController = 3.0;                // TODO: 調整

        // 4-4 旋轉的梯形速度限制（SolversLib TrapezoidProfile，給 ProfiledPIDController 用）
        public static final TrapezoidProfile.Constraints kThetaControllerConstraints =
                new TrapezoidProfile.Constraints(
                        kMaxAngularSpeedRadiansPerSecond,
                        kMaxAngularAccelerationRadiansPerSecondSquared);

        // 4-5 到達判定：誤差小於此值視為到點
        public static final double kPositionToleranceMeters = 0.02;        // TODO: 調整
        public static final double kHeadingToleranceRad = Math.toRadians(2.0); // TODO: 調整
    }

    // =====================================================================
    // 5. OIConstants：操作介面（搖桿）
    // =====================================================================

    public static final class OIConstants {
        // 5-1 搖桿死區：絕對值小於此值視為 0
        public static final double kDeadband = 0.08;
    }
}
