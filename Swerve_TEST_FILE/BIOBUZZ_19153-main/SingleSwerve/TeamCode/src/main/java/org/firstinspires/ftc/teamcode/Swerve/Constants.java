package org.firstinspires.ftc.teamcode.Swerve;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Translation2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.trajectory.TrapezoidProfile;
import org.firstinspires.ftc.teamcode.Swerve.config.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.config.PodConfig;

/**
 * Swerve 常數（參數依調適順序排列，完整步驟見 tests/TUNING_GUIDE.md）
 *
 * 檔案分區（按調適先後）：
 *   1. ModuleConstants：單一模組基本機構參數
 *   2. DriveConstants：底盤規格、硬體名稱 → [階段 1] 轉向與電壓 → [階段 2] Offset 與驅動方向 → [階段 4] 轉向 PIDF → [階段 9] TeleOp 手感
 *   3. GyroConstants：[階段 3-1] Pinpoint 方向 → [階段 3-2] Pinpoint Offset → IMU 備援
 *   4. AutoConstants：自動模式
 *   5. OIConstants：操作介面（搖桿、dpad 調速、heading hold）
 *   6. TeleOpStartConstants：TeleOp 起始位置
 *
 * 座標系：+x 往前、+y 往左、逆時針為正。
 *
 * 角度單位：
 *   - 給人量測、抄寫的角度（offset）用 deg，名稱結尾 Deg
 *   - 其他角度、角速度一律 rad，名稱結尾 Rad / Radians
 *   - deg → rad 只在 SwerveModule 讀取的那一處用 Math.toRadians() 換算一次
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
        // * 轉向 PIDF 改成每顆 pod 各一組，見 DriveConstants 2-5
        public static final double kTurningDeadbandRad = Math.toRadians(1.0); // 單位 rad（= 1°）
        public static final double kAnalogInputMaxVolts = 3.3;                // 單位 V：Control Hub 類比輸入上限

        // 1-3 硬體快取（減少微幅雜訊造成的重複 USB/RS485 寫入）
        public static final double kDriveCachingTolerance = 0.015;
        public static final double kTurnCachingTolerance = 0.005;

        // 1-4 編碼器合理檢查（SwerveModule.update()）
        public static final double kAnalogValidMarginVolts = 0.05;        // TODO: 依實測雜訊調整（單位 V）
        public static final int kEncoderFaultSamples = 3;
        public static final int kEncoderRecoverSamples = 3;
    }

    // =====================================================================
    // 2. DriveConstants：底盤（依調適順序排列）
    // =====================================================================

    public static final class DriveConstants {
        // -----------------------------------------------------------------
        // 2-1 [階段 0] 機構基本規格（速度上限、底盤尺寸、硬體名稱）
        // -----------------------------------------------------------------

        public static final double kMotorFreeSpeedRpm = 6000.0;            // TODO: 確認馬達空轉轉速
        public static final double kPhysicalMaxSpeedMetersPerSecond =
                kMotorFreeSpeedRpm / 60.0 * ModuleConstants.kDriveGearRatio
                        * Math.PI * ModuleConstants.kWheelDiameterMeters;

        // 底盤尺寸（輪子中心到輪子中心）
        public static final double kTrackWidthMeters = 0.1310 * 2;         // TODO: 左右輪距 (m)
        public static final double kWheelBaseMeters = 0.1125 * 2;          // TODO: 前後輪距 (m)

        public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
                new Translation2d(+kWheelBaseMeters / 2, +kTrackWidthMeters / 2),  // FL
                new Translation2d(+kWheelBaseMeters / 2, -kTrackWidthMeters / 2),  // FR
                new Translation2d(-kWheelBaseMeters / 2, +kTrackWidthMeters / 2),  // BL
                new Translation2d(-kWheelBaseMeters / 2, -kTrackWidthMeters / 2)); // BR

        public static final double kDriveBaseRadiusMeters =
                Math.hypot(kWheelBaseMeters / 2, kTrackWidthMeters / 2);
        public static final double kPhysicalMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxSpeedMetersPerSecond / kDriveBaseRadiusMeters;

        // 硬體名稱（要跟 Robot Configuration 一致）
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

        // -----------------------------------------------------------------
        // 2-2 [階段 1] Test_1_ServoDirection_Voltage：轉向方向與編碼器電壓範圍
        // -----------------------------------------------------------------

        // 轉向角度慣例：從上往下看，逆時針（CCW）= 正角度
        public static final boolean kFrontLeftTurnServoReversed = true;   // TODO: Test_1 校正
        public static final boolean kFrontRightTurnServoReversed = true;  // TODO: Test_1 校正
        public static final boolean kBackLeftTurnServoReversed = true;    // TODO: Test_1 校正
        public static final boolean kBackRightTurnServoReversed = true;   // TODO: Test_1 校正

        // 編碼器反轉：預設跟著同模組的伺服（若 Test_1 顯示回授錯誤才分開改）
        public static final boolean kFrontLeftAbsoluteEncoderReversed = kFrontLeftTurnServoReversed;
        public static final boolean kFrontRightAbsoluteEncoderReversed = kFrontRightTurnServoReversed;
        public static final boolean kBackLeftAbsoluteEncoderReversed = kBackLeftTurnServoReversed;
        public static final boolean kBackRightAbsoluteEncoderReversed = kBackRightTurnServoReversed;

        // 絕對編碼器電壓範圍 (V)：0 ≤ min < max ≤ 3.3
        public static final double kFrontLeftAnalogMinVolts = 0.032;      // TODO: Test_1 量測
        public static final double kFrontLeftAnalogMaxVolts = 3.205;      // TODO: Test_1 量測
        public static final double kFrontRightAnalogMinVolts = 0.030;     // TODO: Test_1 量測
        public static final double kFrontRightAnalogMaxVolts = 3.195;     // TODO: Test_1 量測
        public static final double kBackLeftAnalogMinVolts = 0.039;       // TODO: Test_1 量測
        public static final double kBackLeftAnalogMaxVolts = 3.207;       // TODO: Test_1 量測
        public static final double kBackRightAnalogMinVolts = 0.013;      // TODO: Test_1 量測
        public static final double kBackRightAnalogMaxVolts = 3.210;      // TODO: Test_1 量測

        // -----------------------------------------------------------------
        // 2-3 [階段 2] Test_2_AutoSetOffset：零點 Offset 與驅動馬達方向
        // -----------------------------------------------------------------

        // 絕對編碼器零點 offset（備用值，單位 deg，範圍 0 ~ 360；由 Test_2 抄入）
        public static final double kFrontLeftFallbackOffsetDeg = 222.7;   // TODO: Test_2 校正
        public static final double kFrontRightFallbackOffsetDeg = 176.5;  // TODO: Test_2 校正
        public static final double kBackLeftFallbackOffsetDeg = 209.3;    // TODO: Test_2 校正
        public static final double kBackRightFallbackOffsetDeg = 118.5;   // TODO: Test_2 校正

        // Control Hub SharedPreferences 檔名與 key（存 rad，優先於備用值）
        public static final String kOffsetPrefsName = "SimpleSwerveOffsets";
        public static final String kFrontLeftOffsetPrefKey = "front_left_offset_rad";
        public static final String kFrontRightOffsetPrefKey = "front_right_offset_rad";
        public static final String kBackLeftOffsetPrefKey = "back_left_offset_rad";
        public static final String kBackRightOffsetPrefKey = "back_right_offset_rad";

        // 驅動馬達方向：Test_2 按住 B 時輪子應往前滾，往後滾就把對應值反過來
        public static final boolean kFrontLeftDriveMotorReversed = true;  // TODO: Test_2 校正
        public static final boolean kFrontRightDriveMotorReversed = false;// TODO: Test_2 校正
        public static final boolean kBackLeftDriveMotorReversed = true;   // TODO: Test_2 校正
        public static final boolean kBackRightDriveMotorReversed = false; // TODO: Test_2 校正

        // -----------------------------------------------------------------
        // 2-4 [階段 4] Test_4_TurnPID / Test_4b_TurnPID_LiveTuner：轉向 PIDF
        // -----------------------------------------------------------------

        // 誤差以 rad 計：new PidfGains(kP, kI, kD, kF) — P=0.125, D=0.005, F=0.09 * |驅動馬達功率|
        public static final PidfGains kFrontLeftTurnPidf = new PidfGains(0.125, 0.0000, 0.005, 0.09);
        public static final PidfGains kFrontRightTurnPidf = new PidfGains(0.125, 0.0000, 0.005, 0.09);
        public static final PidfGains kBackLeftTurnPidf = new PidfGains(0.125, 0.0000, 0.005, 0.09);
        public static final PidfGains kBackRightTurnPidf = new PidfGains(0.125, 0.0000, 0.005, 0.09);

        // -----------------------------------------------------------------
        // 2-5 [階段 9] TeleOp 手動駕駛上限與電壓補償
        // -----------------------------------------------------------------

        public static final boolean kVoltageCompensation = true;
        public static final double kNominalVoltageVolts = 12.0;
        public static final double kStaticFrictionCoefficient = 0.1;

        public static final double kTeleDriveMaxSpeedMetersPerSecond = kPhysicalMaxSpeedMetersPerSecond;
        public static final double kTeleDriveMaxAngularSpeedRadiansPerSecond = kPhysicalMaxAngularSpeedRadiansPerSecond;
        public static final double kTeleDriveMaxAccelerationUnitsPerSecond = 3.0;
        public static final double kTeleDriveMaxAngularAccelerationUnitsPerSecond = 3.0;

        // -----------------------------------------------------------------
        // 2-6 四顆 pod 完整設定（組裝用，調參請改上面各區，不要改這裡）
        // -----------------------------------------------------------------

        public static final PodConfig kFrontLeftPod = new PodConfig("FL",
                kFrontLeftDriveMotorName, kFrontLeftTurnServoName, kFrontLeftTurnEncoderName,
                kFrontLeftDriveMotorReversed, kFrontLeftTurnServoReversed,
                kFrontLeftAbsoluteEncoderReversed,
                kFrontLeftAnalogMinVolts, kFrontLeftAnalogMaxVolts,
                kFrontLeftFallbackOffsetDeg, kFrontLeftOffsetPrefKey,
                kFrontLeftTurnPidf);

        public static final PodConfig kFrontRightPod = new PodConfig("FR",
                kFrontRightDriveMotorName, kFrontRightTurnServoName, kFrontRightTurnEncoderName,
                kFrontRightDriveMotorReversed, kFrontRightTurnServoReversed,
                kFrontRightAbsoluteEncoderReversed,
                kFrontRightAnalogMinVolts, kFrontRightAnalogMaxVolts,
                kFrontRightFallbackOffsetDeg, kFrontRightOffsetPrefKey,
                kFrontRightTurnPidf);

        public static final PodConfig kBackLeftPod = new PodConfig("BL",
                kBackLeftDriveMotorName, kBackLeftTurnServoName, kBackLeftTurnEncoderName,
                kBackLeftDriveMotorReversed, kBackLeftTurnServoReversed,
                kBackLeftAbsoluteEncoderReversed,
                kBackLeftAnalogMinVolts, kBackLeftAnalogMaxVolts,
                kBackLeftFallbackOffsetDeg, kBackLeftOffsetPrefKey,
                kBackLeftTurnPidf);

        public static final PodConfig kBackRightPod = new PodConfig("BR",
                kBackRightDriveMotorName, kBackRightTurnServoName, kBackRightTurnEncoderName,
                kBackRightDriveMotorReversed, kBackRightTurnServoReversed,
                kBackRightAbsoluteEncoderReversed,
                kBackRightAnalogMinVolts, kBackRightAnalogMaxVolts,
                kBackRightFallbackOffsetDeg, kBackRightOffsetPrefKey,
                kBackRightTurnPidf);

        public static final PodConfig[] kAllPods = {
                kFrontLeftPod, kFrontRightPod, kBackLeftPod, kBackRightPod};
    }

    // =====================================================================
    // 3. GyroConstants：Pinpoint 與 IMU（依調適順序排列）
    // =====================================================================

    public static final class GyroConstants {
        // 3-1 [階段 0] 陀螺儀選擇與硬體名稱
        public static final boolean kUsePinpoint = true;
        public static final String kPinpointName = "pinpoint";             // TODO: Robot Configuration 名稱
        public static final String kImuName = "imu";
        public static final GoBildaPinpointDriver.GoBildaOdometryPods kPinpointPodType =
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD; // TODO: 實際輪型

        // 3-2 [階段 3-1] Test_3_Pinpoint：推前 / 推左判斷方向
        public static final GoBildaPinpointDriver.EncoderDirection kPinpointXPodDirection =
                GoBildaPinpointDriver.EncoderDirection.REVERSED;            // TODO: Test_3 結果
        public static final GoBildaPinpointDriver.EncoderDirection kPinpointYPodDirection =
                GoBildaPinpointDriver.EncoderDirection.REVERSED;            // TODO: Test_3 結果

        // 3-3 [階段 3-2] Pedro Pinpoint Tuner：量測 Pod Offset（單位 mm）
        public static final double kPinpointXPodOffsetMm = 62.6;           // TODO: Pinpoint Tuner 結果
        public static final double kPinpointYPodOffsetMm = -46.0;          // TODO: Pinpoint Tuner 結果

        // 3-4 IMU 安裝方向（僅在不使用 Pinpoint 時啟用）
        public static final RevHubOrientationOnRobot.LogoFacingDirection kHubLogoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;        // TODO: 實際方向
        public static final RevHubOrientationOnRobot.UsbFacingDirection kHubUsbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;       // TODO: 實際方向
    }

    // =====================================================================
    // 4. AutoConstants：自動模式
    // =====================================================================

    public static final class AutoConstants {
        public static final double kMaxSpeedMetersPerSecond =
                DriveConstants.kPhysicalMaxSpeedMetersPerSecond * 0.5;
        public static final double kMaxAngularSpeedRadiansPerSecond =
                DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond * 0.3;

        public static final double kMaxAccelerationMetersPerSecondSquared = 1.0;
        public static final double kMaxAngularAccelerationRadiansPerSecondSquared = Math.PI;

        public static final double kPXController = 1.5;
        public static final double kPYController = 1.5;
        public static final double kPThetaController = 3.0;

        public static final TrapezoidProfile.Constraints kThetaControllerConstraints =
                new TrapezoidProfile.Constraints(
                        kMaxAngularSpeedRadiansPerSecond,
                        kMaxAngularAccelerationRadiansPerSecondSquared);

        public static final double kPositionToleranceMeters = 0.02;
        public static final double kHeadingToleranceRad = Math.toRadians(2.0);
    }

    // =====================================================================
    // 5. OIConstants：操作介面（搖桿）
    // =====================================================================

    public static final class OIConstants {
        public static final double kDeadband = 0.08;

        public static final double kDriveSpeedStartPercent = 100.0;
        public static final double kTurnSpeedStartPercent = 100.0;
        public static final double kSpeedStepPercent = 10.0;
        public static final double kSpeedMinPercent = 10.0;
        public static final double kSpeedMaxPercent = 100.0;

        public static final double kLoopWarningMs = 50.0;

        public static final boolean kHeadingHoldEnabledDefault = true;
        public static final double kHeadingHoldP = 3.0;
        public static final double kHeadingHoldMaxAngularSpeedRadiansPerSecond = Math.PI;
        public static final double kHeadingHoldToleranceDeg = 1.5;
        public static final double kHeadingHoldDelaySec = 0.15;

        // TeleOp 手感與加減速參數（由 ManualControl 使用）
        public static final double kStopSpeedInPerSec = 1.5;                         // 低於此速度（in/s）視為靜止
        public static final double kAccelLimitPerSec = 4.0;                          // 每秒加速上限
        public static final double kDecelLimitPerSec = 10.0;                         // 每秒減速上限
        public static final double kMaxTurnRateRadPerSec = Math.toRadians(540.0);    // 搖桿滿推時目標航向轉速
        public static final double kMaxHeadingLeadRad = Math.toRadians(80.0);        // 目標航向超前上限，避免放手後過衝
        public static final double kHeadingLookaheadSec = 0.12;                      // 航向前瞻預測時間 (s)
        public static final double kMinAlignDriveScale = 0.50;                       // 輪向誤差達 90° 時的最低驅動比例
    }

    // =====================================================================
    // 6. TeleOpStartConstants：TeleOp 起始位置
    // =====================================================================

    public static final class TeleOpStartConstants {
        public static final double kStartXInches = 0.0;
        public static final double kStartYInches = 0.0;
        public static final double kStartHeadingDeg = 0.0;
    }
}
