package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

public final class Constants {
    private Constants() {
    }

    // 單一 swerve module 會共用的物理量、PID、類比編碼器與安全保護設定。
    // 比賽前大多數要調的數值，會先放在這裡作為預設值。
    public static final class ModuleConstants {
        private ModuleConstants() {
        }

        // ===== Drive encoder 換算 =====

        // Drive encoder 換算：馬達 encoder ticks -> 輪子走過的公尺。
        // kDriveGearRatio 代表「馬達轉一圈時，輪子轉幾圈」。
        public static final double kWheelDiameterMeters = 0.058;  // 58mm
        public static final double kDriveGearRatio = 1.0 / 8.8;
        public static final double kDriveEncoderTicksPerMotorRev = 28.0;
        public static final double kDriveTicksToMeters =
                (Math.PI * kWheelDiameterMeters * kDriveGearRatio) / kDriveEncoderTicksPerMotorRev;

        // Axon 類比絕對編碼器通常用約 0V~3.3V 對應 0~360 度。
        // GearRatio_1 的核心假設是：編碼器一圈 = 轉向輪一圈。
        // 每顆 encoder 的實際 min/max 會在 DriveConstants 中獨立設定。
        public static final double kAnalogEncoderRangeVolts = 3.3;  // 硬體供電範圍上限
        public static final double kServoTurnsPerWheelTurn = 1.0;   // 齒輪比

        // ===== Turning PID =====

        // Turning PID 控制 CRServo。這一組是「角度位置控制」，跟 drive PID 分開。
        public static final double kTurnP = 1.0;
        public static final double kTurnI = 0.0;
        public static final double kTurnD = 0.0;

        // 一般駕駛與 init 對齊使用不同輸出上限，避免開機時模組大角度甩動。
        public static final double kTurnMaxOutput = 0.60;      // TeleOp 轉向 PID 輸出上限
        public static final double kTurnInitMaxOutput = 0.25;  // init 對齊時不需要太快，避免甩動。

        // 角度誤差很小時不再輸出，減少 CRServo 在目標附近抖動。
        public static final double kTurnDeadbandRad = Math.toRadians(1.5);  // 1.5 度

        // anti-windup：如果之後把 kTurnI 調大，積分項不會無限制累積。
        public static final double kTurnIntegralMin = -0.25;  // anti-windup
        public static final double kTurnIntegralMax = 0.25;   // anti-windup

        // ===== Drive PID =====

        // v1 預設 drive 開迴路，先讓車能穩定動；速度 PID 可之後再打開調。
        public static final boolean kEnableDrivePID = false;
        public static final double kDriveP = 0.0;
        public static final double kDriveI = 0.0;
        public static final double kDriveD = 0.0;

        // ===== Analog encoder 安全檢查 =====

        // 類比讀值安全檢查：先排除明顯不可能的電壓，再排除角度瞬間跳太大的 spike。
        // spike 比較一定要用 wrap-aware angleDifferenceRad()，不能直接相減。
        // 讀值允許比「該顆 encoder 的校正 min/max」多一點邊界，避免量測雜訊造成誤判。
        public static final double kAnalogVoltageValidityMarginVolts = 0.02;
        public static final double kAnalogMaxDeltaRadPerLoop = Math.toRadians(45.0);
        public static final int kAnalogInvalidSampleThreshold = 3;  // 連續三次讀到不合理值就報錯，避免偶爾 spike 造成整台車停擺。
    }

    // 整台車的硬體名稱、模組方向、底盤尺寸、TeleOp 最大速度與 IMU 安裝方向。
    public static final class DriveConstants {
        private DriveConstants() {
        }

        // ===== Hardware map 名稱 =====

        // 這些字串必須跟 Robot Controller app 裡面的 Configuration 名稱完全一致。
        public static final String kFrontLeftDriveMotorName = "FL";
        public static final String kFrontRightDriveMotorName = "FR";
        public static final String kBackLeftDriveMotorName = "BL";
        public static final String kBackRightDriveMotorName = "BR";

        public static final String kFrontLeftTurningServoName = "FLTurn";
        public static final String kFrontRightTurningServoName = "FRTurn";
        public static final String kBackLeftTurningServoName = "BLTurn";
        public static final String kBackRightTurningServoName = "BRTurn";

        public static final String kFrontLeftAbsoluteEncoderName = "FLEncoder";
        public static final String kFrontRightAbsoluteEncoderName = "FREncoder";
        public static final String kBackLeftAbsoluteEncoderName = "BLEncoder";
        public static final String kBackRightAbsoluteEncoderName = "BREncoder";

        public static final String kImuName = "imu";

        // ===== 硬體反向設定 =====

        // Drive motor、CRServo、analog encoder 各自獨立反向，調車時不要混在一起改。
        public static final boolean kFrontLeftDriveReversed = false;
        public static final boolean kFrontRightDriveReversed = false;
        public static final boolean kBackLeftDriveReversed = false;
        public static final boolean kBackRightDriveReversed = false;

        public static final boolean kFrontLeftTurningServoReversed = false;
        public static final boolean kFrontRightTurningServoReversed = false;
        public static final boolean kBackLeftTurningServoReversed = false;
        public static final boolean kBackRightTurningServoReversed = false;

        public static final boolean kFrontLeftAnalogReversed = false;
        public static final boolean kFrontRightAnalogReversed = false;
        public static final boolean kBackLeftAnalogReversed = false;
        public static final boolean kBackRightAnalogReversed = false;

        // ===== 每顆 analog encoder 的獨立電壓校正 =====
        // 請在 Swerve Analog Min Max Tuner 轉動各模組數圈後，
        // 將 FL/FR/BL/BR 各自量到的 min/max 填入對應欄位。
        // 不要把某一顆 encoder 的範圍直接套用到其他模組。
        public static final double kFrontLeftAnalogMinVolts = 0.00;
        public static final double kFrontLeftAnalogMaxVolts = 3.30;
        public static final double kFrontRightAnalogMinVolts = 0.00;
        public static final double kFrontRightAnalogMaxVolts = 3.30;
        public static final double kBackLeftAnalogMinVolts = 0.00;
        public static final double kBackLeftAnalogMaxVolts = 3.30;
        public static final double kBackRightAnalogMinVolts = 0.00;
        public static final double kBackRightAnalogMaxVolts = 3.30;

        // ===== Offset fallback =====

        // SharedPreferences 沒有存過 offset 時才會用 fallback。
        // 正式校正請跑 Swerve Auto Set Offset，不需要每次改程式重部署。
        public static final double kFrontLeftFallbackOffsetRad = 0.0;
        public static final double kFrontRightFallbackOffsetRad = 0.0;
        public static final double kBackLeftFallbackOffsetRad = 0.0;
        public static final double kBackRightFallbackOffsetRad = 0.0;

        // ===== 底盤尺寸 =====

        // 模組相對機器人中心的位置會影響「原地旋轉」時四輪目標角度。
        public static final double kTrackWidthMeters = 0.22;  //TODO: 先假設 22cm，實際量測後再改。
        public static final double kWheelBaseMeters = 0.22;   //TODO: 先假設 22cm，實際量測後再改。

        // ===== TeleOp 速度與加速度 =====

        //TODO TeleOp 使用的最大速度。先保守調低也可以，等方向都正確後再拉高。
        public static final double kPhysicalMaxSpeedMetersPerSecond = 0.764;  // 0.764 m/s
        public static final double kPhysicalMaxAngularSpeedRadiansPerSecond = 10.879;  // ! 10.879 rad/s = 623.5 deg/s
        public static final double kTeleDriveMaxSpeedMetersPerSecond = kPhysicalMaxSpeedMetersPerSecond;
        public static final double kTeleDriveMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxAngularSpeedRadiansPerSecond / 4; // ! 先保守調低，等方向都正確後再拉高。

        // TODO: 先保守調低，等方向都正確後再拉高。
        // TeleOp 使用的最大加速度。這個值會影響「原地旋轉」時四輪目標角度的計算。
        public static final double kTeleDriveMaxAccelerationUnitsPerSecond = 3.0;
        public static final double kTeleDriveMaxAngularAccelerationUnitsPerSecond = 3.0;

        // ===== IMU 安裝方向 =====

        //TODO: Control Hub 安裝方向。如果 field-oriented 方向怪怪的，第一個要檢查這裡。
        public static final RevHubOrientationOnRobot.LogoFacingDirection kImuLogoFacingDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.UP;
        public static final RevHubOrientationOnRobot.UsbFacingDirection kImuUsbFacingDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    }

    // Driver station 操作相關設定。
    public static final class OIConstants {
        private OIConstants() {
        }

        // 搖桿死區：手放開時微小雜訊不會讓車慢慢漂。
        public static final double kDeadband = 0.08;
        // loop 超過這個時間就提醒，因為 swerve 轉向閉迴路很吃更新頻率。
        public static final double kLoopWarningMs = 40.0;
    }

    // Forward offset 存在 Android SharedPreferences。
    // 用意是：場上跑一次 offset 校正後重開 OpMode 仍保留，不用重編譯。
    public static final class CalibrationConstants {
        private CalibrationConstants() {
        }

        public static final String kPrefsName = "GearRatio1SwerveOffsets";
        public static final String kFrontLeftOffsetKey = "front_left_forward_offset_rad";
        public static final String kFrontRightOffsetKey = "front_right_forward_offset_rad";
        public static final String kBackLeftOffsetKey = "back_left_forward_offset_rad";
        public static final String kBackRightOffsetKey = "back_right_forward_offset_rad";
    }

    /**
     * GoBilda Pinpoint configuration used by autonomous localization.
     *
     * <p>The two offsets follow the Pinpoint convention: the X (forward) pod
     * offset is measured sideways from the tracking point and the Y (strafe)
     * pod offset is measured forwards from the tracking point.  Leave the
     * values at zero until the pod is physically measured on the robot.</p>
     */
    public static final class PinpointConstants {
        private PinpointConstants() {
        }

        public static final String kHardwareName = "pinpoint";

        // Millimetres.  Positive X-pod offset is to the robot's left;
        // positive Y-pod offset is toward the robot's front.
        public static final double kXPodOffsetMm = 0.0;
        public static final double kYPodOffsetMm = 0.0;

        // Set this true only when using a non-goBILDA pod and fill in the
        // number of encoder ticks per millimetre below.
        public static final boolean kUseCustomEncoderResolution = false;
        public static final double kCustomEncoderTicksPerMm = 0.0;

        public static final boolean kForwardEncoderReversed = false;
        public static final boolean kStrafeEncoderReversed = false;
        public static final double kYawScalar = 1.0;

        // Pinpoint health and velocity settings.
        public static final int kMaxConsecutiveInvalidUpdates = 3;
        public static final double kMinimumVelocityDtSeconds = 1.0e-4;
    }
}
