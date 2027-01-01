package org.firstinspires.ftc.teamcode.Swerve;

import org.firstinspires.ftc.teamcode.robot.config.RobotConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Swerve 常數
 * ! 各車不同的數字在 robot/<車名>_Constants.java（寫著 RobotConfig.current 的那些），換機器、調參改那邊；這裡直接寫數字的是各車共用
 * ! 資料夾放在 org.firstinspires.ftc.teamcode 底下，名稱不要改，import 就都不用動
 */
public class Constants {

    // =====================================================================
    // 1. ModuleConstants：單一模組
    // =====================================================================

    public static final class ModuleConstants {

        // 1-1 驅動輪
        public static final double kWheelDiameterMeters = RobotConfig.current.module.kWheelDiameterMeters;
        public static final double kDriveGearRatio = RobotConfig.current.module.kDriveGearRatio;

        // 1-2 停止門檻（鎖死，不調）
        public static final double kMinDriveSpeedMps = 0.008;

        // 1-2-1 收油煞車（鎖死，不調）：輪子比目標快超過此值，該圈功率給 0
        public static final double kBrakeAssistMps = 0.10;

        // 1-2-2 自動起步先對輪：誤差進到這個百分比就出發（100% = 差 90°，5% = 4.5°）；調大 = 早出發但偏比較多
        // ! 不要小於 3%：輪子誤差 2° 以內就會停著不動（1-3-1 死區），門檻太小會每次都等到 kStartAlignMaxSec
        public static final double kStartAngleErrorPercent = 5.0;  // 單位 %，範圍 3 ~ 100
        public static final double kStartAlignedRad =
                Math.toRadians(90.0 * kStartAngleErrorPercent / 100.0);      // % → rad 只在這裡換算
        // ! 鎖死，不調：伺服壞掉永遠轉不到位，所以最多等這麼久就照樣出發
        public static final double kStartAlignMaxSec = 0.6;

        // 1-3 轉向
        // 1-3-1 死區遲滯（鎖死，不調）：誤差小於 1° 停下來，之後超過 2° 才重新動
        public static final double kTurningDeadbandRad = Math.toRadians(1.0);   // = 1°
        public static final double kTurningLeaveRad = Math.toRadians(2.0);      // = 2°
        // 1-3-1-1 自寫自動行駛中改用這組（鎖死，不調）：邊走邊慢慢轉時輪子只差幾度，死區太大車頭會一頓一頓
        public static final double kDrivingTurnDeadbandRad = Math.toRadians(0.2);   // = 0.2°
        public static final double kDrivingTurnLeaveRad = Math.toRadians(0.4);      // = 0.4°
        // 1-3-2 翻面遲滯（鎖死，不調）：誤差超過 90° + 15° 才改成「輪子轉另一邊、馬達反轉」
        public static final double kFlipHysteresisRad = Math.toRadians(15.0);   // = 15°
        // 1-3-3 轉向伺服規格（Axon 6 V：0.12 s / 60°）
        public static final double kServoMaxRadPerSec = RobotConfig.current.module.kServoMaxRadPerSec;
        public static final double kAnalogInputMaxVolts = 3.3;

        // 1-4 硬體寫入快取（鎖死，不調）
        public static final double kPowerCachingTolerance = 0.005;
        // ! 就算功率沒變，超過這個時間也要重寫一次：上一筆命令若在線上遺失，馬達會一直轉
        public static final double kPowerRefreshSec = 0.5;
    }

    // =====================================================================
    // 2. DriveConstants：底盤
    // =====================================================================

    public static final class DriveConstants {

        // 2-1 速度上限 = 馬達空轉 RPM / 60 × 齒輪比 × π × 輪徑（6000 RPM ≈ 2.09 m/s）
        public static final double kMotorFreeSpeedRpm = RobotConfig.current.drive.kMotorFreeSpeedRpm;
        public static final double kPhysicalMaxSpeedMetersPerSecond =
                kMotorFreeSpeedRpm / 60.0 * ModuleConstants.kDriveGearRatio
                        * Math.PI * ModuleConstants.kWheelDiameterMeters;

        // 2-2 底盤尺寸（輪子中心到輪子中心）
        public static final double kTrackWidthMeters = RobotConfig.current.drive.kTrackWidthMeters;
        public static final double kWheelBaseMeters = RobotConfig.current.drive.kWheelBaseMeters;

        // 2-2-1 四顆輪子相對車子中心的位置（順序 FL, FR, BL, BR；單位 m，x 往前、y 往左）
        public static final double[] kWheelXMeters = {
                +kWheelBaseMeters / 2, +kWheelBaseMeters / 2, -kWheelBaseMeters / 2, -kWheelBaseMeters / 2};
        public static final double[] kWheelYMeters = {
                +kTrackWidthMeters / 2, -kTrackWidthMeters / 2, +kTrackWidthMeters / 2, -kTrackWidthMeters / 2};

        // 2-2-2 車身外框（含最外面的保險桿）：模擬器畫多大、離牆多近、TeleOp 起點都用它
        public static final double kRobotLengthMeters = RobotConfig.current.drive.kRobotLengthMeters;
        public static final double kRobotWidthMeters = RobotConfig.current.drive.kRobotWidthMeters;

        // 2-2-3 最大旋轉角速度 = 線速度 / 輪子到中心距離
        public static final double kDriveBaseRadiusMeters =
                Math.hypot(kWheelBaseMeters / 2, kTrackWidthMeters / 2);
        public static final double kPhysicalMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxSpeedMetersPerSecond / kDriveBaseRadiusMeters;

        // 2-3 驅動前饋（12 V 下）：功率 = kS × sign(v) + kV × v
        public static final double kDriveKsPower = RobotConfig.current.drive.kDriveKsPower;
        public static final double kDriveKvPowerPerMps = RobotConfig.current.drive.kDriveKvPowerPerMps;
        public static final double kMaxAchievableSpeedMps =
                (1.0 - kDriveKsPower) / kDriveKvPowerPerMps;         // 12 V 全功率可達速度
        public static final double kMinAchievableSpeedMps = 0.1;     // 低電壓時的下限

        // 2-4 電壓補償（只補驅動馬達）
        public static final boolean kTeleOpVoltageCompensation = RobotConfig.current.drive.kTeleOpVoltageCompensation;
        public static final boolean kAutoVoltageCompensation = RobotConfig.current.drive.kAutoVoltageCompensation;
        public static final double kNominalVoltageVolts = 12.0;
        public static final double kLowBatteryVolts = 11.5;          // 低於此值在畫面提醒換電池
        public static final double kVoltageReadSec = 0.25;           // 鎖死，不調

        // 2-5 Saved Preferences 檔名
        // ! 改了檔名或 key，Control Hub 上的舊存檔就讀不到，會退回 fallbackOffsetDeg
        public static final String kOffsetPrefsName = "SimpleSwerveOffsets";

        // 2-6 四顆 pod 的設定（順序 FL, FR, BL, BR，跟 kWheelXMeters 一致）
        public static final PodConfig kFrontLeftPod = RobotConfig.current.drive.kFrontLeftPod;

        public static final PodConfig kFrontRightPod = RobotConfig.current.drive.kFrontRightPod;

        public static final PodConfig kBackLeftPod = RobotConfig.current.drive.kBackLeftPod;

        public static final PodConfig kBackRightPod = RobotConfig.current.drive.kBackRightPod;

        // 2-6-1 四顆一起（順序 FL, FR, BL, BR）
        public static final PodConfig[] kAllPods = {
                kFrontLeftPod, kFrontRightPod, kBackLeftPod, kBackRightPod};
    }

    // =====================================================================
    // 3. GyroConstants：Pinpoint、Control Hub IMU（可選）
    // =====================================================================

    public static final class GyroConstants {

        // 3-1 硬體名稱
        public static final String kPinpointName = RobotConfig.current.gyro.kPinpointName;

        // 3-1-1 車頭方向用誰的：false = Pinpoint（預設），true = Control Hub 內建的 IMU
        public static boolean kUseControlHubImu = RobotConfig.current.gyro.kUseControlHubImu;
        public static final String kControlHubImuName = RobotConfig.current.gyro.kControlHubImuName;
        public static final RevHubOrientationOnRobot.LogoFacingDirection kControlHubLogoFacing = RobotConfig.current.gyro.kControlHubLogoFacing;
        public static final RevHubOrientationOnRobot.UsbFacingDirection kControlHubUsbFacing = RobotConfig.current.gyro.kControlHubUsbFacing;

        // 3-2 Pinpoint 設定
        public static final GoBildaPinpointDriver.GoBildaOdometryPods kPinpointPodType = RobotConfig.current.gyro.kPinpointPodType;

        // 3-2-1 pod offset：單位 mm，相對機器人中心；X pod 左正右負，Y pod 前正後負
        public static final double kPinpointXPodOffsetMm = RobotConfig.current.gyro.kPinpointXPodOffsetMm;
        public static final double kPinpointYPodOffsetMm = RobotConfig.current.gyro.kPinpointYPodOffsetMm;

        // 3-2-2 方向：推前 / 推左的位移是負的就改 REVERSED
        public static final GoBildaPinpointDriver.EncoderDirection kPinpointXPodDirection = RobotConfig.current.gyro.kPinpointXPodDirection;
        public static final GoBildaPinpointDriver.EncoderDirection kPinpointYPodDirection = RobotConfig.current.gyro.kPinpointYPodDirection;

        // 3-3 讀取失敗與校正（鎖死，不調）
        public static final double kPoseLostSec = 0.2;
        public static final double kImuCalibrateMinSec = 0.4;        // 校正命令送出後至少等這麼久
        public static final double kImuCalibrateTimeoutSec = 1.0;    // 最多等這麼久
    }

    // =====================================================================
    // 4. AutoConstants：自寫自動
    // =====================================================================

    public static final class AutoConstants {

        // 4-1 速度與角速度上限（鎖死，不調；每一段的速度在路徑裡用 .speed() 選）
        // * 自動的 100%：只用可達速度的 85%，留 15% 給修正位置、轉車頭與電壓下降；用滿的話沒有力氣修正，會走歪、衝過頭
        public static final double kTopSpeedMps = DriveConstants.kMaxAchievableSpeedMps * 0.85;   // ≈ 1.79
        public static final double kDefaultSegmentSpeedMps =
                DriveConstants.kMaxAchievableSpeedMps * 0.7;                    // ≈ 1.47，路徑沒寫速度時用
        public static final double kMaxAngularSpeedRadiansPerSecond =
                DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond * 0.5;  // ≈ 6
        public static final double kMaxAngularAccelerationRadiansPerSecondSquared = 2.0 * Math.PI;

        // 4-2 要調的 5 個（網頁「自寫自動」那一章，順序：3 平移 → 1 加速度、2 減速度（同一步）→ 4 朝向 → 5 彎道）
        public static final double kMaxAccelerationMetersPerSecondSquared = RobotConfig.current.auto.kMaxAccelerationMetersPerSecondSquared;
        public static final double kMaxDecelMetersPerSecondSquared = RobotConfig.current.auto.kMaxDecelMetersPerSecondSquared;
        public static final double kPTranslation = RobotConfig.current.auto.kPTranslation;
        public static final double kPThetaController = RobotConfig.current.auto.kPThetaController;
        public static final double kMaxLateralAccelMps2 = RobotConfig.current.auto.kMaxLateralAccelMps2;

        // 4-3 到點判定（鎖死，不調）：位置、朝向都在容許內，而且車子幾乎停住，維持 kSettleTimeSec
        public static final double kPositionToleranceMeters = 0.02;
        public static final double kHeadingToleranceRad = Math.toRadians(2.0);   // = 2°
        public static final double kSettleTimeSec = 0.15;

        // 4-3-1 死區（鎖死，不調）：誤差小於此值就停止出力
        // ! 死區一定要小於 4-3 的容許值，不然永遠不算到點
        public static final double kPositionDeadbandMeters = 0.005;
        public static final double kHeadingDeadbandRad = Math.toRadians(0.5);    // = 0.5°

        // 4-4 逾時（鎖死，不調）
        // 段逾時 =（預估時間 + 尾端逾時）× 倍數 + 額外秒數
        public static final double kPathEndTimeoutSec = 0.5;         // 到終點旁邊不動後，再等這麼久
        public static final double kSegmentTimeoutScale = 2.0;       // 無單位，≥ 1
        public static final double kSegmentTimeoutExtraSec = 1.0;

        // 4-5 控制迴圈（鎖死，不調）
        public static final double kMaxControlDtSec = 0.05;          // dt 上限
    }

    // =====================================================================
    // 5. OIConstants：TeleOp 操作
    // =====================================================================

    public static final class OIConstants {

        // 5-1 搖桿死區：絕對值小於此值視為 0
        public static final double kDeadband = RobotConfig.current.oi.kDeadband;

        // 5-2 平移 / 旋轉的平順限制：只有 5-2-1 起步打滑或翹頭才改，其他鎖死
        // 5-2-1 換方向與起步的加速度上限：不能超過輪胎抓地力（約 8 ~ 9），超過只會打滑或翹起來
        public static final double kTeleMaxAccelMps2 = RobotConfig.current.oi.kTeleMaxAccelMps2;
        public static final double kTeleMaxDecelMps2 = RobotConfig.current.oi.kTeleMaxDecelMps2;
        // 5-2-1-1 起步推力上限：驅動馬達的電流 ≈ 這個 × 堵轉電流，全速行駛不受影響
        public static final double kTeleMaxPushPower = RobotConfig.current.oi.kTeleMaxPushPower;
        // 5-2-2 驅動馬達的反應延遲（鎖死，不調）：加速時多給「加速度 × 此時間」的速度，車子才跟得上
        // ! 自寫自動（PathFollower）起步也用這個值
        public static final double kDriveLagSec = 0.25;
        // 5-2-3 旋轉反打（鎖死，不調）：車子還在往另一邊快轉時先煞車，慢於此角速度才開始反推
        public static final double kTeleMaxReverseLeadRadPerSec = 8.0;

        // 5-3 dpad 調速：速度 = 搖桿 × (百分比 / 100) × 12 V 全功率可達速度（kMaxAchievableSpeedMps）
        public static final double kDriveSpeedStartPercent = RobotConfig.current.oi.kDriveSpeedStartPercent;
        public static final double kTurnSpeedStartPercent = RobotConfig.current.oi.kTurnSpeedStartPercent;
        public static final double kSpeedStepPercent = RobotConfig.current.oi.kSpeedStepPercent;
        public static final double kSpeedMinPercent = RobotConfig.current.oi.kSpeedMinPercent;
        public static final double kSpeedMaxPercent = RobotConfig.current.oi.kSpeedMaxPercent;

        // 5-4 Heading hold：放開旋轉搖桿後鎖住當下車頭方向
        public static final boolean kHeadingHoldEnabledDefault = RobotConfig.current.oi.kHeadingHoldEnabledDefault;
        public static final double kHeadingHoldP = RobotConfig.current.oi.kHeadingHoldP;
        public static final double kHeadingHoldMaxAngularSpeedRadiansPerSecond = RobotConfig.current.oi.kHeadingHoldMaxAngularSpeedRadiansPerSecond;
        public static final double kHeadingHoldToleranceDeg = RobotConfig.current.oi.kHeadingHoldToleranceDeg;
        public static final double kHeadingHoldToleranceRad =
                Math.toRadians(kHeadingHoldToleranceDeg);                  // deg → rad 只在這裡換算
        public static final double kHeadingHoldEngageRadPerSec = 0.2;
        public static final double kHeadingHoldMaxWaitSec = 1.0;
    }

    // =====================================================================
    // 6. TeleOpStartConstants：TeleOp 起始位置
    // =====================================================================

    public static final class TeleOpStartConstants {

        // 6-1 起始位置（Pedro 座標，單位 in / deg；SwerveSubsystem 建構子換算一次）
        // 藍方籃框的正前方：車尾貼著 x = 0 那面牆，車頭朝籃框
        // ! 實車也要擺在這裡再按 INIT，不然程式以為的位置是錯的，砲台會瞄歪
        // TODO: 自動階段停車點固定後，填入自動結束時的位置
        public static final double kStartXInches = DistanceUnit.METER.toInches(DriveConstants.kRobotLengthMeters) / 2;
        public static final double kStartYInches = 58.0;          // = 147.3 cm
        public static final double kStartHeadingDeg = 0.0;           // 單位 deg，範圍 -180 ~ 180

        // 6-2 Auto → TeleOp 位置交接：存值沒過期就用它，否則用 6-1
        public static final boolean kUseAutoEndPose = true;
        public static final double kAutoPoseValidSec = 120.0;

        // 6-3 駕駛視角：搖桿往前對應的場地朝向（單位 deg，範圍 -180 ~ 180）
        // 6-3-1 比賽用：手動在 INIT 按 X（藍）/ B（紅）選
        // TODO: 依駕駛站位置確認
        public static final double kBlueForwardHeadingDeg = 180.0;
        public static final double kRedForwardHeadingDeg = 0.0;
        // 6-3-2 調參網頁與模擬器用，不分聯盟
        public static final double kDriverForwardHeadingDeg = 0.0;
        public static final double kDriverForwardHeadingRad =
                Math.toRadians(kDriverForwardHeadingDeg);             // deg → rad 只在這裡換算
    }

    // =====================================================================
    // 7. PodConfig：一顆 pod 的全部設定（數值填在 2-6）
    // =====================================================================

    /**
     * 一顆 pod 的設定格式，SwerveSubsystem 與 PedroConstants 共用
     * ! 編碼器方向一律跟著轉向伺服（turnServoReversed），不一致的話輪子會一直轉不停
     */
    public static final class PodConfig {

        // 7-1 名稱
        public final String podName;             // pod 代號
        public final String driveMotorName;
        public final String turnServoName;
        public final String turnEncoderName;

        // 7-2 方向
        public final boolean driveMotorReversed;
        public final boolean turnServoReversed;

        // 7-3 絕對編碼器
        public final double analogMinVolts;      // 量到的最低電壓 = 0°
        public final double analogMaxVolts;      // 量到的最高電壓 = 360°
        public final double fallbackOffsetDeg;   // 單位 deg，範圍 0 ~ 360，Saved Preferences 沒有值時用
        public final String offsetPrefKey;       // Saved Preferences 的 key（存 rad，結尾 _rad）

        // 7-4 轉向
        public final double turnHalfSpeedPower;
        public final PidfGains turnPidf;

        public PodConfig(String podName,
                         String driveMotorName, String turnServoName, String turnEncoderName,
                         boolean driveMotorReversed, boolean turnServoReversed,
                         double analogMinVolts, double analogMaxVolts, double turnHalfSpeedPower,
                         double fallbackOffsetDeg, String offsetPrefKey,
                         PidfGains turnPidf) {
            this.podName = podName;
            this.driveMotorName = driveMotorName;
            this.turnServoName = turnServoName;
            this.turnEncoderName = turnEncoderName;
            this.driveMotorReversed = driveMotorReversed;
            this.turnServoReversed = turnServoReversed;
            this.analogMinVolts = analogMinVolts;
            this.analogMaxVolts = analogMaxVolts;
            this.turnHalfSpeedPower = turnHalfSpeedPower;
            this.fallbackOffsetDeg = fallbackOffsetDeg;
            this.offsetPrefKey = offsetPrefKey;
            this.turnPidf = turnPidf;
        }
    }

    // =====================================================================
    // 8. PidfGains：轉向增益
    // =====================================================================

    /** 誤差一律以 rad 計 */
    public static final class PidfGains {

        public final double kP;   // power / rad
        public final double kD;   // power / (rad/s)
        public final double kF;   // power，範圍 0 ~ 1

        public PidfGains(double kP, double kD, double kF) {
            this.kP = kP;
            this.kD = kD;
            this.kF = kF;
        }

        @Override
        public String toString() {
            return String.format("P=%.3f D=%.4f F=%.3f", kP, kD, kF);
        }
    }
}
