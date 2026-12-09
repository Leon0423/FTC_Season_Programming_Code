package org.firstinspires.ftc.teamcode.Swerve;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Translation2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.trajectory.TrapezoidProfile;
import org.firstinspires.ftc.teamcode.Swerve.config.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.config.PodConfig;

/**
 * Swerve 常數
 *
 * 檔案分區：
 *   1. ModuleConstants：單一模組（驅動 / 轉向）
 *   2. DriveConstants：底盤尺寸、硬體名稱、各 pod 設定（電壓範圍、offset、PIDF）
 *   3. GyroConstants：陀螺儀（Pinpoint 名稱 / 輪型 / offset / 方向、IMU 安裝方向）
 *   4. AutoConstants：自動模式（速度上限、位置 P 控制）
 *   5. OIConstants：操作介面（搖桿死區、dpad 調速、loop 警告、heading hold）
 *   6. TeleOpStartConstants：TeleOp 起始位置（自動結束停車點）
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
        // * 轉向 PIDF 改成每顆 pod 各一組，見 DriveConstants 2-7
        public static final double kTurningDeadbandRad = Math.toRadians(1.0); // 單位 rad（= 1°）
        public static final double kAnalogInputMaxVolts = 3.3;                // 單位 V：Control Hub 類比輸入上限

        // 1-3 硬體快取（參考 SolversLib MotorEx / CRServoEx）：
        //     新功率跟上次寫入的差距小於此值就不寫入硬體，減少每個 loop 的 I2C/USB 寫入時間
        public static final double kDriveCachingTolerance = 0.005;        // TODO: 調整
        public static final double kTurnCachingTolerance = 0.005;         // TODO: 調整

        // 1-4 編碼器合理檢查（SwerveModule.update()）
        // * 電壓允許超出「這顆 pod 量到的 min/max」多少，避免量測雜訊被誤判
        public static final double kAnalogValidMarginVolts = 0.05;           // TODO: 依實測雜訊調整（單位 V）
        // * 連續幾筆無效 → FAULT；FAULT 時連續幾筆有效 → 恢復 OK
        public static final int kEncoderFaultSamples = 3;
        public static final int kEncoderRecoverSamples = 3;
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
                kPhysicalMaxSpeedMetersPerSecond / kDriveBaseRadiusMeters;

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
        // * 這台車的編碼器原本是順時針為正，所以四顆預設都是 true
        // * 每個模組只要改自己的 TurnServoReversed，同模組的編碼器會自動跟著改
        public static final boolean kFrontLeftTurnServoReversed = true;   // TODO: 校正
        public static final boolean kFrontRightTurnServoReversed = true;  // TODO: 校正
        public static final boolean kBackLeftTurnServoReversed = true;    // TODO: 校正
        public static final boolean kBackRightTurnServoReversed = true;   // TODO: 校正

        // 2-4-2 編碼器反轉：跟著同模組的伺服，不要在這裡直接改
        // ! 編碼器和伺服必須一起反轉，不然 PID 回授方向相反會一直轉
        public static final boolean kFrontLeftAbsoluteEncoderReversed = kFrontLeftTurnServoReversed;
        public static final boolean kFrontRightAbsoluteEncoderReversed = kFrontRightTurnServoReversed;
        public static final boolean kBackLeftAbsoluteEncoderReversed = kBackLeftTurnServoReversed;
        public static final boolean kBackRightAbsoluteEncoderReversed = kBackRightTurnServoReversed;

        // 2-5 絕對編碼器電壓範圍 (V)：每顆 pod 各自量測
        // * 用 SwerveOffsetCalibration 手轉輪子一圈，抄下顯示的 minV / maxV
        // ! 一定要 0 ≤ min < max ≤ 3.3（Control Hub 類比輸入上限 3.3V），否則建構子會丟錯
        public static final double kFrontLeftAnalogMinVolts = 0.004;    // TODO: 量測
        public static final double kFrontLeftAnalogMaxVolts = 3.197;    // TODO: 量測
        public static final double kFrontRightAnalogMinVolts = 0.002;   // TODO: 量測
        public static final double kFrontRightAnalogMaxVolts = 3.185;   // TODO: 量測
        public static final double kBackLeftAnalogMinVolts = 0.006;     // TODO: 量測
        public static final double kBackLeftAnalogMaxVolts = 3.184;     // TODO: 量測
        public static final double kBackRightAnalogMinVolts = 0.001;    // TODO: 量測
        public static final double kBackRightAnalogMaxVolts = 3.192;    // TODO: 量測

        // 2-5-1 絕對編碼器零點 offset（備用值）：輪子朝正前方時讀到的「原始角度」
        // * 讀取順序：Control Hub Saved Preferences 有存 → 用存檔；沒有 → 用這裡的值
        // * 單位 deg，範圍 0 ~ 360（直接抄 SwerveOffsetCalibration 顯示的 raw 角度）
        // ! 這裡寫 deg，不要填 rad；程式讀取時才用 Math.toRadians() 換算一次
        public static final double kFrontLeftFallbackOffsetDeg = 134.7;   // TODO: 校正
        public static final double kFrontRightFallbackOffsetDeg = 178.2;  // TODO: 校正
        public static final double kBackLeftFallbackOffsetDeg = 148.1;    // TODO: 校正
        public static final double kBackRightFallbackOffsetDeg = 244.0;   // TODO: 校正（原本寫 -116.0，同一個角度，改成 0 ~ 360 範圍）

        // 2-5-2 Control Hub Saved Preferences（SharedPreferences）的檔名與 key
        // * 存的是 rad，所以 key 結尾 _rad
        // ! 改了檔名或 key，舊的存檔就讀不到，會退回 2-5-1 的備用值
        public static final String kOffsetPrefsName = "SimpleSwerveOffsets";
        public static final String kFrontLeftOffsetPrefKey = "front_left_offset_rad";
        public static final String kFrontRightOffsetPrefKey = "front_right_offset_rad";
        public static final String kBackLeftOffsetPrefKey = "back_left_offset_rad";
        public static final String kBackRightOffsetPrefKey = "back_right_offset_rad";

        // 2-6 TeleOp 手動駕駛上限（給 SwerveJoystickCmd 用）
        public static final double kTeleDriveMaxSpeedMetersPerSecond = kPhysicalMaxSpeedMetersPerSecond;                  // TODO: 調整TeleOp平移全速
        public static final double kTeleDriveMaxAngularSpeedRadiansPerSecond = kPhysicalMaxAngularSpeedRadiansPerSecond;  // TODO: 調整TeleOp旋轉全速

        // 2-6-1 平移加速度限制（x、y 搖桿各自套用）
        // * 單位是「搖桿值/秒」，不是 m/s²。0 到全速的時間 = 1 / 此值（4.0 → 0.25 秒）
        // * 換算加速度 = 此值 × kTeleDriveMaxSpeedMetersPerSecond（4.0 × 2.09 ≈ 8.4 m/s²）
        // * 平移建議從 3.0 開始（≈ 6.3 m/s²），可調範圍 2.0 ~ 4.0
        // * 旋轉建議 4.0，可調範圍 3.0 ~ 6.0（旋轉比平移不容易翹輪）
        // ! 一次只改一個值，用充飽的電池在比賽用地墊上測試

        // * 調整建議：
        // * 啟動時輪子打滑、空轉	        - 0.5
        // * 起步或煞車時車頭、車尾翹起	    - 0.5
        // * 急加速時電壓掉很多、Hub 重啟   - 0.5
        // * 駕駛覺得反應遲鈍	            + 0.5
        // * 放開搖桿後滑太遠、對位困難	    + 0.5
        public static final double kTeleDriveMaxAccelerationUnitsPerSecond = 3.0;         // TODO: 調整TeleOp平移加速度限制

        // 2-6-2 旋轉加速度限制
        public static final double kTeleDriveMaxAngularAccelerationUnitsPerSecond = 3.0;  // TODO: 調整TeleOp旋轉加速度限制

        // 2-7 轉向 PIDF：每顆 pod 各一組（new PidfGains(P, I, D, F)）
        // * 誤差以 rad 計：P = power/rad，I = power/(rad·s)，D = power/(rad/s)
        // * F = 靜摩擦前饋 (power)：誤差超過死區時加上 F × sign(誤差)，範圍 0 ~ 1
        // * 初始值 P = 2.0（原本 0.15 / 0.4 太小：差 10° 只出 0.03 ~ 0.07 的力，邊轉邊平移時輪子嚴重落後，實際移動方向會往旋轉方向偏）
        // ! 實車若輪子在目標附近來回抖動，先降 P（例如 1.5），或加一點 D
        public static final PidfGains kFrontLeftTurnPidf = new PidfGains(2.0, 0.0, 0.0, 0.0);   // TODO: 調整
        public static final PidfGains kFrontRightTurnPidf = new PidfGains(2.0, 0.0, 0.0, 0.0);  // TODO: 調整
        public static final PidfGains kBackLeftTurnPidf = new PidfGains(2.0, 0.0, 0.0, 0.0);    // TODO: 調整
        public static final PidfGains kBackRightTurnPidf = new PidfGains(2.0, 0.0, 0.0, 0.0);   // TODO: 調整

        // 2-7-1 電壓補償（仿照 Pedro Swerve.getVoltageNormalized()）
        // * 電池電壓低時把驅動功率放大、電壓高時縮小，讓同一個搖桿量在不同電量下速度差不多
        // * 補償係數 = (標稱 − 標稱 × 靜摩擦) / (電壓 − 標稱² / 電壓 × 靜摩擦)
        // * 只補償驅動馬達，轉向伺服不補償（跟 Pedro 一樣）
        public static final boolean kVoltageCompensation = true;
        public static final double kNominalVoltageVolts = 12.0;             // 單位 V（Pedro 預設 12.0）
        public static final double kStaticFrictionCoefficient = 0.1;        // 無單位，範圍 0 ~ 1（Pedro 預設 0.1）

        // 2-8 四顆 pod 的完整設定（SwerveSubsystem / pedro.Constants 共用）
        // * 這裡只是把上面的常數組起來，調參數請改上面各區，不要改這裡
        // ! 要放在 DriveConstants 最後面，Java 不允許往後引用 static final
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

        // 2-8-1 順序固定 FL, FR, BL, BR（跟 kDriveKinematics 一致）
        public static final PodConfig[] kAllPods = {
                kFrontLeftPod, kFrontRightPod, kBackLeftPod, kBackRightPod};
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

        // 3-2-1 Pinpoint 設定（SwerveSubsystem 與 pedro/Constants 共用，只改這裡）
        // * 輪型：決定 encoder 每 mm 幾個 tick，距離才會準
        public static final GoBildaPinpointDriver.GoBildaOdometryPods kPinpointPodType =
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD; // TODO: 實際輪型
        // * pod offset（單位 mm，量的是 pod 相對 Pinpoint 追蹤中心 = 機器人中心）
        // * X pod（量前後的輪子）offset：在中心左邊為正、右邊為負
        // * Y pod（量左右的輪子）offset：在中心前面為正、後面為負
        // ! 只影響位置（旋轉時兩顆輪子的位移補償），朝向不受影響
        public static final double kPinpointXPodOffsetMm = 62.6;            // TODO: 量測或 Pinpoint Tuner 結果
        public static final double kPinpointYPodOffsetMm = -46.0;           // TODO: 量測或 Pinpoint Tuner 結果
        // * 方向：用 Test_3_Pinpoint 推前 / 推左，位移是負的就改 REVERSED
        public static final GoBildaPinpointDriver.EncoderDirection kPinpointXPodDirection =
                GoBildaPinpointDriver.EncoderDirection.FORWARD;               // TODO: Test_3_Pinpoint 結果
        public static final GoBildaPinpointDriver.EncoderDirection kPinpointYPodDirection =
                GoBildaPinpointDriver.EncoderDirection.FORWARD;               // TODO: Test_3_Pinpoint 結果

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

        // 5-2 dpad 調速（TeleOp）：速度 = 搖桿 × (百分比 / 100) × kTeleDriveMax...
        // * dpad 上 / 下：平移 ± 一格；dpad 右 / 左：旋轉 ± 一格
        public static final double kDriveSpeedStartPercent = 100.0;  // 平移開場百分比
        public static final double kTurnSpeedStartPercent = 100.0;   // 旋轉開場百分比
        public static final double kSpeedStepPercent = 10.0;         // 每按一下加減幾 %
        public static final double kSpeedMinPercent = 10.0;          // 最低 %
        public static final double kSpeedMaxPercent = 100.0;         // 最高 %

        // 5-3 loop 時間：超過這個值 telemetry 顯示警告（swerve 轉向閉迴路很吃更新頻率）
        public static final double kLoopWarningMs = 50.0;            // 單位 ms

        // 5-4 Heading hold（TeleOp）：放開旋轉搖桿後，自動鎖住當下車頭方向
        // * 修正角速度 (rad/s) = kP × 角度誤差 (rad)，再限制在 ± 最大修正角速度
        // * 放開搖桿後先等旋轉限制器減速到 0，再等 kHeadingHoldDelaySec 才鎖，吸收慣性，避免被拉回去
        public static final boolean kHeadingHoldEnabledDefault = true;       // 開場是否開啟（B 鍵切換）
        public static final double kHeadingHoldP = 3.0;                      // TODO: 調整，單位 (rad/s) / rad
        public static final double kHeadingHoldMaxAngularSpeedRadiansPerSecond = Math.PI; // TODO: 調整，單位 rad/s
        public static final double kHeadingHoldToleranceDeg = 1.5;           // TODO: 調整，單位 deg，誤差小於此值不修正
        public static final double kHeadingHoldDelaySec = 0.15;              // TODO: 調整，單位 s
        // ! 車頭在目標附近左右擺動 → 降 kHeadingHoldP；被撞歪後拉不回來 → 升 kHeadingHoldP
    }

    // =====================================================================
    // 6. TeleOpStartConstants：TeleOp 起始位置
    // =====================================================================

    public static final class TeleOpStartConstants {
        // 6-1 TeleOp 啟動時直接把位置 / 朝向設成這裡的值（不再 resetPosAndIMU 歸零）
        // * 用 Pedro 的座標抄寫：單位 in / deg，x 往前、y 往左、逆時針為正
        // * 程式讀取時才換算成公尺 / rad（只在 SwerveSubsystem 建構子換算一次）
        // TODO: 自動階段停車點固定後，填入自動結束時的位置
        public static final double kStartXInches = 0.0;
        public static final double kStartYInches = 0.0;
        public static final double kStartHeadingDeg = 0.0;  // 單位 deg，範圍 -180 ~ 180
    }
}
