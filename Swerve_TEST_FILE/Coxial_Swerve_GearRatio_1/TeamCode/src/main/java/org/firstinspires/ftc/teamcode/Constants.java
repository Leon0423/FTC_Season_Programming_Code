package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

public final class Constants {
    private Constants() {
    }

    public static final class ModuleConstants {
        private ModuleConstants() {
        }

        // ===== Drive encoder 換算 =====

        // Drive encoder 換算：馬達 encoder ticks -> 輪子走過的公尺。
        // kDriveGearRatio 代表「馬達轉一圈時，輪子轉幾圈」。
        public static final double kWheelDiameterMeters = 0.050;  // TODO: measure the installed wheel, currently 58mm assumption.
        public static final double kDriveGearRatio = 1.0 / 7.5; // TODO: verify motor-to-wheel ratio on this drivetrain.
        public static final double kDriveEncoderTicksPerMotorRev = 28.0; // TODO: verify the installed motor encoder CPR.
        public static final double kDriveTicksToMeters =
                (Math.PI * kWheelDiameterMeters * kDriveGearRatio) / kDriveEncoderTicksPerMotorRev;

        // Axon 類比絕對編碼器通常用約 0V~3.3V 對應 0~360 度。
        // GearRatio_1 的核心假設是：編碼器一圈 = 轉向輪一圈。
        // 每顆 encoder 的實際 min/max 會在 DriveConstants 中獨立設定。
        public static final double kAnalogEncoderRangeVolts = 3.3;  // TODO: verify Hub/encoder voltage limit; 3.3V is the current assumption.
        public static final double kServoTurnsPerWheelTurn = 1.0;   // TODO: verify the actual steering gear ratio.

        // ===== Turning PID =====

        // Turning PID 控制 CRServo。這一組是「角度位置控制」，跟 drive PID 分開。
        public static final double kTurnP = 0.15; // TODO: tune on the assembled module.
        public static final double kTurnI = 0.00; // TODO: tune only if steady-state error remains.
        public static final double kTurnD = 0.00; // TODO: tune after P is stable.

        // ===== 輸出百分比（全速 = 100%）=====
        // 所有限速統一寫成「全速的百分之幾」，程式裡只用 SwerveMath.percentToScale(%) 換成倍率。
        // Drive motor：最後輸出的 power 直接乘上 (kDriveMaxOutputPercent / 100)。
        public static final double kDriveMaxOutputPercent = 100.0;     // drive motor 全速的 %（auto / TeleOp 都套用）
        // 轉向 CRServo：PID 輸出的上限 = ±(百分比 / 100)。實際轉向快慢主要還是看 kTurnP。
        public static final double kTurnMaxOutputPercent = 100.0;      // 一般駕駛（原本 60%）
        public static final double kTurnInitMaxOutputPercent = 100.0;  // init 對齊（原本 25%）；開機甩太大力可再調低

        // 角度誤差很小時不再輸出，減少 CRServo 在目標附近抖動。
        public static final double kTurnDeadbandRad = Math.toRadians(1.0);  // TODO: tune allowable steering error.

        // 靜摩擦前饋：Axon CRServo 在很小的 power 下根本不會動（servo 本身有死區）。
        // 只要誤差在 deadband 外，就額外加上 sign(誤差) * 這個值，讓小角度誤差也推得動。
        // 調法：慢慢加大到「輪子在小誤差時剛好會動、但不來回抖」為止，通常 0.02~0.08。
        public static final double kTurnStaticOutput = 0.04; // TODO: tune on the assembled module.

        // anti-windup：如果之後把 kTurnI 調大，積分項不會無限制累積。
        public static final double kTurnIntegralMin = -0.25;  // TODO: tune anti-windup bound.
        public static final double kTurnIntegralMax = 0.25;   // TODO: tune anti-windup bound.

        // ===== Drive PID =====

        // v1 預設 drive 開迴路，先讓車能穩定動；速度 PID 可之後再打開調。
        public static final boolean kEnableDrivePID = false;
        // 轉向誤差越大，drive 輸出越小（乘上 cos(誤差)）。測試轉向方向時可在 Panels 關閉比較。
        public static final boolean kEnableCosineCompensation = true;
        public static final double kDriveP = 0.0; // TODO: tune only after open-loop drive is validated.
        public static final double kDriveI = 0.0; // TODO: tune only after open-loop drive is validated.
        public static final double kDriveD = 0.0; // TODO: tune only after open-loop drive is validated.
        public static final double kDriveStopSpeedThresholdMps = 0.001; // TODO: tune when a zero-speed command should stop the drive motor.

        // ===== Analog encoder 安全檢查 =====

        // 類比讀值安全檢查：先排除明顯不可能的電壓，再排除角度瞬間跳太大的 spike。
        // spike 比較一定要用 wrap-aware angleDifferenceRad()，不能直接相減。
        // 讀值允許比「該顆 encoder 的校正 min/max」多一點邊界，避免量測雜訊造成誤判。
        public static final double kAnalogVoltageValidityMarginVolts = 0.02; // TODO: tune around measured electrical noise.
        public static final double kAnalogMaxDeltaRadPerLoop = Math.toRadians(45.0); // TODO: tune against loop rate and steering speed.
        public static final int kAnalogInvalidSampleThreshold = 3;  // TODO: tune transient rejection versus fault response time.
    }

    // 整台車的硬體名稱、模組方向、底盤尺寸、TeleOp 最大速度與 IMU 安裝方向。
    public static final class DriveConstants {
        private DriveConstants() {
        }

        // ===== Hardware map 名稱 =====

        // TODO:
        public static final String kFrontLeftDriveMotorName = "lf";
        public static final String kFrontRightDriveMotorName = "rf";
        public static final String kBackLeftDriveMotorName = "lb";
        public static final String kBackRightDriveMotorName = "rb";

        public static final String kFrontLeftTurningServoName = "lfTurn";
        public static final String kFrontRightTurningServoName = "rfTurn";
        public static final String kBackLeftTurningServoName = "lbTurn";
        public static final String kBackRightTurningServoName = "rbTurn";

        public static final String kFrontLeftAbsoluteEncoderName = "lfTurnEncoder";
        public static final String kFrontRightAbsoluteEncoderName = "rfTurnEncoder";
        public static final String kBackLeftAbsoluteEncoderName = "lbTurnEncoder";
        public static final String kBackRightAbsoluteEncoderName = "rbTurnEncoder";

        public static final String kImuName = "imu";

        // ===== 硬體反向設定 =====

        // TODO: Drive motor、CRServo、analog encoder 反向
        public static final boolean kFrontLeftDriveReversed = true;
        public static final boolean kFrontRightDriveReversed = false;
        public static final boolean kBackLeftDriveReversed = true;
        public static final boolean kBackRightDriveReversed = false;

        // 轉向角度慣例：從上往下看，逆時針（CCW）= 正角度。
        // 這台車的 encoder 原本是順時針為正，以前是靠「kinematics 前後輪 X 對調」
        // 加上「左搖桿 Y 沒加負號」互相抵消，平移看起來正常，但旋轉 / field-oriented 會偏。
        // 現在改成在感測器這層反向，讓角度回到標準 CCW 為正，kinematics 用標準座標。
        // encoder 反向時 servo 也必須一起反向，不然 PID 回授方向相反會一直轉。
        // 測試：跑 _3_SwerveEncoderDirectionTest，從上看逆時針轉輪子，delta 必須為正。
        // 如果這個改動測出來是錯的，把它改回 false，並把 SwerveSubsystem 的 kinematics 改回舊版。
        public static final boolean kSteeringSensorsMirrored = true;

        public static final boolean kFrontLeftTurningServoReversed = kSteeringSensorsMirrored;
        public static final boolean kFrontRightTurningServoReversed = kSteeringSensorsMirrored;
        public static final boolean kBackLeftTurningServoReversed = kSteeringSensorsMirrored;
        public static final boolean kBackRightTurningServoReversed = kSteeringSensorsMirrored;

        public static final boolean kFrontLeftAnalogReversed = kSteeringSensorsMirrored;
        public static final boolean kFrontRightAnalogReversed = kSteeringSensorsMirrored;
        public static final boolean kBackLeftAnalogReversed = kSteeringSensorsMirrored;
        public static final boolean kBackRightAnalogReversed = kSteeringSensorsMirrored;

        // ===== 每顆 analog encoder 的獨立電壓校正 =====
        // 請在 Swerve Analog Min Max Tuner 轉動各模組數圈後，
        // 將 FL/FR/BL/BR 各自量到的 min/max 填入對應欄位。
        // 不要把某一顆 encoder 的範圍直接套用到其他模組。
        public static final double kFrontLeftAnalogMinVolts = 0.004; // TODO: copy measured FL minimum from the tuner.
        public static final double kFrontLeftAnalogMaxVolts = 3.197; // TODO: copy measured FL maximum from the tuner.
        public static final double kFrontRightAnalogMinVolts = 0.002; // TODO: copy measured FR minimum from the tuner.
        public static final double kFrontRightAnalogMaxVolts = 3.185; // TODO: copy measured FR maximum from the tuner.
        public static final double kBackLeftAnalogMinVolts = 0.006; // TODO: copy measured BL minimum from the tuner.
        public static final double kBackLeftAnalogMaxVolts = 3.184; // TODO: copy measured BL maximum from the tuner.
        public static final double kBackRightAnalogMinVolts = 0.001; // TODO: copy measured BR minimum from the tuner.
        public static final double kBackRightAnalogMaxVolts = 3.192; // TODO: copy measured BR maximum from the tuner.

        // ===== Offset fallback =====

        // SharedPreferences 沒有存過 offset 時才會用 fallback。
        // 正式校正請跑 Swerve Auto Set Offset，不需要每次改程式重部署。
        public static final double kFrontLeftFallbackOffsetRad = 134.7; // TODO: measure FL forward offset if no saved calibration exists.
        public static final double kFrontRightFallbackOffsetRad = 178.2; // TODO: measure FR forward offset if no saved calibration exists.
        public static final double kBackLeftFallbackOffsetRad = 148.1; // TODO: measure BL forward offset if no saved calibration exists.
        public static final double kBackRightFallbackOffsetRad = -116.0; // TODO: measure BR forward offset if no saved calibration exists.

        // ===== 底盤尺寸 =====

        // 模組相對機器人中心的位置會影響「原地旋轉」時四輪目標角度。
        public static final double kTrackWidthMeters = 0.1310 * 2;  //TODO: 先假設 22cm，實際量測後再改。
        public static final double kWheelBaseMeters = 0.1125 * 2;   //TODO: 先假設 22cm，實際量測後再改。

        // ===== TeleOp 速度與加速度 =====

        // TeleOp 最大速度 = 物理極限（100%）。要限速請改 SwerveTuning.teleopDrivePercent / teleopTurnPercent，
        // 不要在這裡再乘別的係數，避免兩個地方同時限速。
        // 理論最高速 = 馬達空轉 RPM / 60 * kDriveGearRatio * pi * 輪徑。
        // 假設 6000 RPM 裸馬達（28 CPR）：6000/60 * (1/7.5) * pi * 0.050 ≈ 2.09 m/s。
        // 這個值是「power 1.0 對應幾 m/s」，設太大（例如 20）會讓自動路徑的速度指令只剩 1/10 的 power。
        public static final double kMotorFreeSpeedRpm = 6000.0; // TODO: verify the drive motor free speed.
        public static final double kPhysicalMaxSpeedMetersPerSecond =
                kMotorFreeSpeedRpm / 60.0 * ModuleConstants.kDriveGearRatio
                        * Math.PI * ModuleConstants.kWheelDiameterMeters;
        // 原地旋轉時輪子在半徑 r 的圓上跑：omega_max = v_max / r。
        public static final double kPhysicalMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxSpeedMetersPerSecond / Math.hypot(kTrackWidthMeters / 2.0, kWheelBaseMeters / 2.0);
        public static final double kTeleDriveMaxSpeedMetersPerSecond = kPhysicalMaxSpeedMetersPerSecond;
        public static final double kTeleDriveMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxAngularSpeedRadiansPerSecond; // TODO: choose the driver limit after field testing.

        // TODO: 先保守調低，等方向都正確後再拉高。
        // TeleOp 使用的最大加速度。這個值會影響「原地旋轉」時四輪目標角度的計算。
        public static final double kTeleDriveMaxAccelerationUnitsPerSecond = 4.0; // TODO: tune for traction and loop rate.
        public static final double kTeleDriveMaxAngularAccelerationUnitsPerSecond = 4.0; // TODO: tune for traction and loop rate.

        // ===== IMU 安裝方向 =====

        //TODO: Control Hub 安裝方向。如果 field-oriented 方向怪怪的，第一個要檢查這裡。
        public static final RevHubOrientationOnRobot.LogoFacingDirection kImuLogoFacingDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        public static final RevHubOrientationOnRobot.UsbFacingDirection kImuUsbFacingDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    }

    // Driver station 操作相關設定。
    public static final class OIConstants {
        private OIConstants() {
        }

        // 搖桿死區：手放開時微小雜訊不會讓車慢慢漂。
        public static final double kDeadband = 0.08; // TODO: tune for this gamepad's stick noise.
        // loop 超過這個時間就提醒，因為 swerve 轉向閉迴路很吃更新頻率。
        public static final double kLoopWarningMs = 40.0; // TODO: tune warning threshold for the target control loop rate.
        public static final double kIdleSpeedThresholdMps = 0.001; // TODO: tune when X-lock should engage after releasing sticks.
    }

    // Forward offset 存在 Android SharedPreferences。
    // 用意是：場上跑一次 offset 校正後重開 OpMode 仍保留，不用重編譯。
    public static final class CalibrationConstants {
        private CalibrationConstants() {
        }

        // encoder 方向反過來後，舊的 offset 數值不能用（角度正負相反）。
        // 換一個存檔名稱，強制重新跑 Swerve Auto Set Offset，避免沿用錯的 offset。
        public static final String kPrefsName = "GearRatio1SwerveOffsets_CcwPositive";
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
        public static final double kXPodOffsetMm = 62.6; // TODO: measure Pinpoint X-pod offset in mm.
        public static final double kYPodOffsetMm = -46.0; // TODO: measure Pinpoint Y-pod offset in mm.

        // Set this true only when using a non-goBILDA pod and fill in the
        // number of encoder ticks per millimetre below.
        public static final boolean kUseCustomEncoderResolution = false;
        public static final double kCustomEncoderTicksPerMm = 0.0; // TODO: fill only when using a non-goBILDA pod.

        public static final boolean kForwardEncoderReversed = true;
        public static final boolean kStrafeEncoderReversed = true;
        public static final double kYawScalar = 1.0; // TODO: calibrate Pinpoint yaw scale on the assembled robot.

        // Pinpoint health and velocity settings.
        public static final int kMaxConsecutiveInvalidUpdates = 3; // TODO: tune localization fault response time.
        public static final double kMinimumVelocityDtSeconds = 1.0e-4; // TODO: tune for the control loop clock resolution.
    }
}
