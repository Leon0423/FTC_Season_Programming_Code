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
 *   2. DriveConstants：底盤尺寸、硬體名稱、各 pod 設定（電壓範圍、offset、PIDF）、電壓補償、驅動前饋
 *   3. GyroConstants：陀螺儀（Pinpoint 名稱 / 輪型 / offset / 方向、IMU 安裝方向）
 *   4. AutoConstants：自寫 Auto（速度 / 加減速上限、平移 P、朝向 profile、到點判定、曲線）
 *   5. OIConstants：操作介面（搖桿死區、dpad 調速、loop 警告、heading hold）
 *   6. TeleOpStartConstants：TeleOp 起始位置、Auto 位置交接、駕駛視角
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
        public static final double kWheelDiameterMeters = 0.050;          // TODO: 實際輪子直徑 單位:m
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
        // * 用 Test_1_ServoDirection_Voltage 讓輪子轉一圈以上，抄下顯示的 minV / maxV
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
        // * 單位 deg，範圍 0 ~ 360（直接抄 Test_2_AutoSetOffset 顯示的 FallbackOffsetDeg）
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
        public static final double kTeleDriveMaxSpeedMetersPerSecond = kPhysicalMaxSpeedMetersPerSecond;                        // TODO: 調整TeleOp平移全速
        // * 旋轉全速取物理上限的一半（≈ 6 rad/s ≈ 350°/s），跟 Auto 的旋轉上限一致
        // ! 邊走邊轉時，每顆輪子的目標角度會以「車子角速度」一起轉；
        // ! 這個值若超過轉向伺服最高轉速（Axon MAX MK2 無負載：Servo Hub 6 V ≈ 8.7 rad/s），輪子追不上 → 角度誤差衝到 90° → cos 縮放讓輪子幾乎停 → 頓挫
        public static final double kTeleDriveMaxAngularSpeedRadiansPerSecond = kPhysicalMaxAngularSpeedRadiansPerSecond * 0.5;  // TODO: 調整TeleOp旋轉全速

        // 2-6-1 平移加速度限制（VectorSlewRateLimiter：限制 (x, y) 向量長度的變化，不分軸）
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
        public static final double kTeleDriveMaxAccelerationUnitsPerSecond = 4.0;         // TODO: 調整TeleOp平移加速度限制

        // 2-6-2 旋轉加速度限制（0 到旋轉全速 = 1 / 此值 = 0.25 秒）
        public static final double kTeleDriveMaxAngularAccelerationUnitsPerSecond = 4.0;  // TODO: 調整TeleOp旋轉加速度限制

        // 2-7 轉向 PIDF：每顆 pod 各一組（new PidfGains(P, I, D, F)）
        // * 誤差以 rad 計：P = power/rad，I = power/(rad·s)，D = power/(rad/s)
        // * F = 靜摩擦前饋 (power)：誤差超過死區時加上 F × sign(誤差)，範圍 0 ~ 1
        // * 初始值 P = 2.0（原本 0.15 / 0.4 太小：差 10° 只出 0.03 ~ 0.07 的力，邊轉邊平移時輪子嚴重落後，實際移動方向會往旋轉方向偏）
        // ! 實車若輪子在目標附近來回抖動，先降 P（例如 1.5），或加一點 D
        public static final PidfGains kFrontLeftTurnPidf = new PidfGains(0.27, 0.0, 0.02, 0.5);   // TODO: 調整
        public static final PidfGains kFrontRightTurnPidf = new PidfGains(0.27, 0.0, 0.02, 0.5);  // TODO: 調整
        public static final PidfGains kBackLeftTurnPidf = new PidfGains(0.27, 0.0, 0.02, 0.5);    // TODO: 調整
        public static final PidfGains kBackRightTurnPidf = new PidfGains(0.27, 0.0, 0.02, 0.5);   // TODO: 調整

        // 2-7-1 電壓補償（自寫底盤 SwerveSubsystem.setModuleStates() 用）
        // * 功率 = 12 V 下需要的功率 × (標稱電壓 / 電池電壓)，包住整個前饋（含 kS）
        // * 電壓低時「可達速度」也跟著降，normalize 用目前電壓下的可達速度，四輪功率才不會超過 1
        // * 只補償驅動馬達，轉向伺服不補償
        // * Pedro 的 setDesiredPower() 不受這裡影響：Pedro 的補償由 pedro.VoltageCompensatedDrivetrain 處理
        // * TeleOp / Auto 分開設定：SwerveSubsystem 預設用 Auto 的值，Swerve_TeleOp 建立後改成 TeleOp 的值
        // * TeleOp 關補償：全推 = 功率 1.0，電池飽時比較快、沒電時比較慢（駕駛自己會修正）
        // * Auto 開補償：同樣的速度命令跑出同樣的速度，路徑速度與前饋才準
        public static final boolean kTeleOpVoltageCompensation = false;
        public static final boolean kAutoVoltageCompensation = true;
        public static final double kNominalVoltageVolts = 12.0;             // 單位 V：前饋常數量測時換算到的標稱電壓

        // 2-7-2 驅動前饋（SolversLib SimpleMotorFeedforward）：12 V 下的功率 = kS × sign(v) + kV × v
        // * 用 tests/_6_DriveFeedforwardTest 回歸求出 kS、kV 後抄回來
        // * 預設值 kS = 0、kV = 1 / kPhysicalMax：跟舊的「power = v / kPhysicalMax」完全相同，TeleOp 行為不變
        // ! kS 沒量之前維持 0：Auto 最後幾公分的小速度可能推不動車
        public static final double kDriveKsPower = 0.0;                     // TODO: 前饋測試結果，單位 power，範圍 0 ~ 1（12 V 下）
        public static final double kDriveKvPowerPerMps =
                1.0 / kPhysicalMaxSpeedMetersPerSecond;                     // TODO: 前饋測試結果，單位 power / (m/s)（12 V 下）
        // * 12 V 時功率 1.0 跑得到的速度（Auto 速度上限的參考），單位 m/s
        public static final double kMaxAchievableSpeedMps = (1.0 - kDriveKsPower) / kDriveKvPowerPerMps;
        // ! 電壓極低時「目前電壓下的可達速度」可能 ≤ 0，至少當成這個值，避免除以 0 或負值
        public static final double kMinAchievableSpeedMps = 0.1;            // 單位 m/s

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
        // ! Pedro 的 Pinpoint Tuner 產生的值單位是 in，填到這裡要 × 25.4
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
        // 4-1 速度上限
        // * 每段路徑可以各自指定速度上限；PathBuilder.line(x, y, heading) / curve(cp, x, y, heading)
        // * 不帶速度時用這個預設值（從 12 V 可達速度打折）
        // ! Swerve_PoseAuto 的預設路徑有自己寫明速度（kSegmentSpeedMps），改這裡不會影響那些段
        // ! 邊走邊轉的段建議 ≤ 可達速度 80%，留輪速給旋轉
        public static final double kDefaultSegmentSpeedMps =
                DriveConstants.kMaxAchievableSpeedMps * 0.7;                   // TODO: 調整，單位 m/s（≈ 1.47 m/s）
        public static final double kMaxAngularSpeedRadiansPerSecond =
                DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond * 0.5; // TODO: 調整，單位 rad/s（≈ 6 rad/s）

        // 4-2 加速度 / 減速度上限
        // * 加速只限制往上（上次速度 + a × dt）；減速交給 √(2 × 減速度 × 剩餘距離)
        // * 短距離（例如 24 in = 0.61 m）跑不到速度上限，總時間主要由加減速決定：
        // *   1.0 / 0.8 m/s² 時最高只到 ≈ 0.74 m/s；2.5 / 2.0 m/s² 時可到 ≈ 1.16 m/s
        // ! 模擬器的驅動輪沒有慣性，加減速值會不會打滑 / 翹車只能在實車確認
        // ! 煞車時車子點頭或輪子打滑 → 先降 kMaxDecel；起步打滑 → 降 kMaxAcceleration
        public static final double kMaxAccelerationMetersPerSecondSquared = 2.5;        // TODO: 調整，單位 m/s²（TeleOp ≈ 6.3）
        public static final double kMaxDecelMetersPerSecondSquared = 2.0;               // TODO: 調整，單位 m/s²，通常比加速度小
        public static final double kMaxAngularAccelerationRadiansPerSecondSquared = 2.0 * Math.PI; // TODO: 調整，單位 rad/s²

        // 4-3 平移 P：目標速度 (m/s) = kPTranslation × 剩餘距離 (m)，只在最後幾公分起作用
        // * 交叉距離 d* = 2 × kMaxDecel / kP²：2.0 減速度、kP = 6 → d* ≈ 11 cm
        // ! kP 太小（例如 1.5）時 d* ≈ 0.7 m，最後近 1 m 都是指數收斂，2 cm 要好幾秒
        // ! kP 大時 kS 一定要先量（_6_DriveFeedforwardTest），不然最後幾公分的小速度推不動車
        public static final double kPTranslation = 6.0;                    // TODO: 調整，單位 (m/s) / m

        // 4-4 朝向：TrapezoidProfile（梯形角速度）+ P 追 profile 的 setpoint
        // * omega = setpoint 速度（前饋）+ kPThetaController × (setpoint 位置 − 目前朝向)
        public static final double kPThetaController = 3.0;                // TODO: 調整，單位 (rad/s) / rad
        // * F 項（仿照 Pedro heading PIDF 的 F）：omega 再加 kFTheta × sign(目標 − 目前朝向)
        // * 用來推過靜摩擦：P 在小誤差時角速度太小、車頭轉不動，F 給一個固定的最小角速度
        // * 只在誤差 ≥ headingDeadbandRad 時加，死區內不加，避免在目標附近來回抖
        // ! 太大會在目標附近左右抖（每次越過目標就反向推一次）；從 0 開始慢慢加
        public static final double kFThetaRadPerSec = 0.0;                 // TODO: 調整，單位 rad/s，範圍 0 ~ 1
        public static final TrapezoidProfile.Constraints kThetaControllerConstraints =
                new TrapezoidProfile.Constraints(
                        kMaxAngularSpeedRadiansPerSecond,
                        kMaxAngularAccelerationRadiansPerSecondSquared);

        // 4-5 到達判定：誤差小於容許值、而且連續維持 kSettleTimeSec 才算到點；或尾端逾時（kPathEndTimeoutSec）
        public static final double kPositionToleranceMeters = 0.02;        // TODO: 調整，單位 m
        public static final double kHeadingToleranceRad = Math.toRadians(2.0); // TODO: 調整，單位 rad（= 2°）
        public static final double kSettleTimeSec = 0.15;                  // TODO: 調整，單位 s
        // * 尾端逾時（仿照 Pedro pathEndTimeoutConstraint）：「到尾端」之後最多再等這麼久，沒停穩也算到點
        // * 到尾端 = 位置進入 kPositionToleranceMeters，而且朝向 profile 已經走完（原地轉的段要先轉完才開始計時）
        // * 計時開始後不會歸 0：車子在容許邊緣來回晃、或車頭差一點轉不過去，時間到就換下一段
        // ! 這不是「半路卡住」的逾時：沒進入容許範圍就不會開始計時
        public static final double kPathEndTimeoutSec = 0.5;               // TODO: 調整，單位 s（Pedro 預設 500 ms）
        // * 停止輸出的死區（跟上面的「到點容許」分開）：誤差小於死區才把輸出歸 0，
        // * 所以車子會繼續往目標收斂，不會一進容許範圍（約 2 cm / 2°）就停在邊緣
        // ! 死區一定要小於容許值，不然車子會停在容許範圍外、永遠不算到點
        // ! kS 還沒量時，最後幾公分的小速度可能推不動車，車子會停在死區與容許值之間；這樣仍然會到點
        // * 段逾時（被擋住保護）：每段從開始就計時，超過「預估時間 × 倍數 + 額外秒數」就強制換下一段
        // * 預估時間 = max(平移梯形時間, 朝向梯形時間) + 尾端逾時，依每段距離 / 角度 / 速度上限自動算
        // ! 跟上面的尾端逾時不同：這個不需要先進入容許範圍，車子被對手 / 場地擋住也會結束
        public static final double kSegmentTimeoutScale = 2.0;             // 無單位：預估時間的倍數（≥ 1）
        public static final double kSegmentTimeoutExtraSec = 1.0;          // 單位 s：額外寬限時間
        public static final double kPositionDeadbandMeters = 0.005;        // 單位 m：小於此距離平移輸出 0，避免 kS 在目標附近來回推
        public static final double kHeadingDeadbandRad = Math.toRadians(0.5); // 單位 rad（= 0.5°）：小於此誤差且 profile 走完時角速度輸出 0

        // 4-6 控制迴圈
        // ! dt 超過此值就當成此值，避免 loop 卡頓一次時速度 / profile 一口氣跳太多
        public static final double kMaxControlDtSec = 0.05;                // 單位 s

        // 4-7 Pinpoint 健康檢查：連續幾圈不是 READY 才停止 Auto（跟 kEncoderFaultSamples 同樣作法）
        public static final int kPinpointFaultSamples = 3;

        // 4-8 曲線（距離參數化 Bézier 跟隨）
        public static final double kPCrossTrack = 3.0;                     // TODO: 調整，單位 (m/s) / m：偏離曲線時拉回來的力道
        public static final double kMaxLateralAccelMps2 = 2.0;             // TODO: 調整，單位 m/s²：彎道降速（越小彎道越慢）
        public static final double kCurveHandoffMeters = 0.10;             // 單位 m：剩多少距離交給 DriveToPose 停穩
        public static final int kCurveSampleCount = 100;                   // 曲線取樣點數
        public static final double kClosestSearchWindowMeters = 0.3;       // 單位 m：findClosest 往前找的範圍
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
        public static final boolean kHeadingHoldEnabledDefault = false;      // 開場預設關閉，需要時按 B 開啟
        public static final double kHeadingHoldP = 3.0;                      // TODO: 調整，單位 (rad/s) / rad
        public static final double kHeadingHoldMaxAngularSpeedRadiansPerSecond = Math.PI; // TODO: 調整，單位 rad/s
        public static final double kHeadingHoldToleranceDeg = 1.5;           // TODO: 調整，單位 deg，誤差小於此值不修正
        public static final double kHeadingHoldDelaySec = 0.15;              // TODO: 調整，單位 s
        // ! 車頭在目標附近左右擺動 → 降 kHeadingHoldP；被撞歪後拉不回來 → 升 kHeadingHoldP
        // * 自動調參：Swerve_PIDF_LiveTuner + tools/pidf_tuner，PIDF 收斂後自動搜尋 kHeadingHoldP，
        // * 並給 ToleranceDeg / DelaySec 建議值（儀表板「Heading hold」區），結果手動抄回這裡

        // 5-5 起步對齊（TeleOp）：任一顆輪向誤差超過此值時，平移速度不再變大，等輪子轉到位再加速
        // * 解決「停車後往 90° 方向起步，路線變圓弧」：輪子邊轉邊推時，前半段會往舊方向推
        // * 越小越直，但起步延遲越久；設成 90 以上等於關閉（optimize 後誤差最多 90°）
        // * 延遲主要由轉向伺服最高轉速決定（伺服 8 rad/s 約多 0.12 s、5 rad/s 約多 0.2 s），調轉向 P 幾乎沒差
        // * 實車比較：開啟時每次換方向起步都要等輪子轉到位，轉向 PIDF 還沒調好時車子明顯變慢
        // * （舊版 Coxial_Swerve_GearRatio_1 沒有這個功能，起步比較快），所以預設關閉
        // ! 關閉後停車換 90° 方向起步，路線會稍微變圓弧；轉向 PIDF 調好後可再開來比較
        public static final boolean kDriveAlignEnabled = false;
        public static final double kDriveAlignToleranceDeg = 30.0;  // 單位 deg，範圍 0 ~ 90（固定值，不列入調參）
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

        // 6-2 Auto → TeleOp 位置交接（PoseStorage）
        // * Auto 每圈把位置寫進 PoseStorage；TeleOp 建立 SwerveSubsystem 時，存值沒過期就用它，否則用 6-1
        public static final boolean kUseAutoEndPose = true;
        public static final double kAutoPoseValidSec = 120.0;  // 單位 s：存值超過這個時間就當作過期

        // 6-3 駕駛視角：駕駛手「搖桿往前」對應的場地朝向（Pedro 座標，逆時針為正）
        // * field-centric 時搖桿方向會先轉這個角度，再交給底盤；預設 0 = 搖桿往前就是場地 +x，跟舊版相同
        // * TeleOp 按 A（swerve.resetDriverForward()）時，朝向會設成這個值，代表「車頭現在朝駕駛手的前方」；zeroHeading() 仍是設成 0
        // ? 紅 / 藍聯盟駕駛站位置不同時，要分成兩個值，還是在 TeleOp init 時用按鍵選？
        public static final double kDriverForwardHeadingDeg = 0.0;  // TODO: 依駕駛站位置設定，單位 deg，範圍 -180 ~ 180
    }
}
