package org.firstinspires.ftc.teamcode.Swerve;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/**
 * Swerve 常數：換機器、調參時只改這個檔（Pedro 專用的數字與選項在 pedro/PedroConstants）
 *
 * 第一次看這個專案：點開 TeamCode/src/main/assets/swerve_tuner/index.html（教學在首頁，不用連機器）
 *
 * ── 搬到別的專案要複製什麼 ──────────────────────────────
 *   1. teamcode/Swerve/                   整個資料夾（底盤、自動、調參都在裡面）
 *      teamcode/Swerve_*.java              四個比賽 OpMode，放在 Swerve 資料夾旁邊
 *   2. teamcode/arch/                     整個資料夾（OpMode 底層與機構框架）
 *   3. TeamCode/src/main/assets/swerve_tuner/   調參網頁與教學，只有 index.html 一個檔
 *   4. build.dependencies.gradle          mavenCentral、dairy、bylazar 三個來源，pedropathing 與 fullpanels 兩行相依
 *   5. 重存輪子零點                       零點存在 Control Hub 裡，不在程式裡（網頁「輪子零點」或 Test_2）
 *   ! 資料夾放在 org.firstinspires.ftc.teamcode 底下，名稱不要改，import 就都不用動
 *   teamcode/subsystem/                 進球、飛輪、砲台（Swerve_TeleOp 與調參的 OpMode 都會用到，要一起帶）
 *   可以不帶：最外層的 tools/（DesktopSim 電腦模擬、調參工具）與 .run/（執行選單），機器人不需要它們
 *
 * ── 資料夾裡有什麼 ──────────────────────────────────────
 *   teamcode/              比賽用的 OpMode：Swerve_TeleOp、Swerve_PathTeleOp（偏了會走回來）、Swerve_PoseAuto、Swerve_Autonomous
 *   Swerve/                平常只改這個檔（Constants）
 *   Swerve/pedro/          Pedro Pathing 的設定（用 Pedro 才要調）
 *   Swerve/core/           平常不用打開：SwerveSubsystem、SwerveModule、TurnController、小工具
 *   Swerve/core/teleop/    手動：搖桿換算成底盤速度
 *   Swerve/core/auto/      自寫自動的路徑與跟隨
 *   Swerve/core/tuning/    調參 OpMode「Swerve_Tuner」與 Test_1 ~ Test_3
 *   subsystem/             進球、飛輪、砲台、瞄準（手動已掛上）、Limelight（還沒用）；用法見 SubsystemConstants
 *   arch/                  加新機構看這裡：arch/op/OpBehavior 有範例與注意事項
 *
 * ── 單位與座標 ──────────────────────────────────────────
 * 座標系：+x 往前、+y 往左、逆時針為正
 * 角度：給人抄寫的用 deg（名稱結尾 Deg），其他一律 rad（結尾 Rad / Radians）
 *
 * 要調的數字：開 OpMode「Swerve_Tuner」，電腦在 Android Studio 上方選「DesktopSim」按 ▶，選「接真的機器」，照網頁的步驟做，
 *   從設名稱、存零點到兩種自動都在裡面，最後一步按「確定，寫進程式」就會直接改這個檔
 *   機器不在手邊：直接點開同一個 index.html 也能看步驟；
 *   想練習：一樣開 DesktopSim，選「模擬練習」，車子換成電腦模擬的
 *
 * 檔案分區：
 *   1. ModuleConstants：單一模組
 *   2. DriveConstants：底盤
 *   3. GyroConstants：Pinpoint、Control Hub IMU（可選）
 *   4. AutoConstants：自寫自動
 *   5. OIConstants：TeleOp 操作
 *   6. TeleOpStartConstants：TeleOp 起始位置
 *   7. PodConfig：一顆 pod 的設定格式
 *   8. PidfGains：轉向增益格式
 */
public class Constants {

    // =====================================================================
    // 1. ModuleConstants：單一模組
    // =====================================================================

    public static final class ModuleConstants {

        // 1-1 驅動輪
        // ! 驅動馬達沒有裝 encoder，輪徑與齒輪比只用來算理論最高速度（2-1）
        // TODO: 換機器要重新確認輪徑與齒輪比
        public static final double kWheelDiameterMeters = 0.050;   // 單位 m
        public static final double kDriveGearRatio = 1.0 / 7.5;    // 輪子轉數 / 馬達轉數

        // 1-2 停止門檻（鎖死，不調）
        // 目標輪速低於此值就停止；算對準降速時也用它判斷哪幾顆會出力
        public static final double kMinDriveSpeedMps = 0.008;      // 單位 m/s

        // * 輪子沒對準時的驅動降速沒有參數，公式見 SwerveSubsystem.alignmentScale

        // 1-2-1 收油煞車（鎖死，不調；原因見 SwerveModule 類別說明）
        // 輪子實際速度比目標快超過此值 → 該圈功率給 0（BRAKE），不然車子只會滑行
        public static final double kBrakeAssistMps = 0.10;         // 單位 m/s

        // 1-2-2 自動起步先對輪（自寫與 Pedro 共用，要調只改 kStartAngleErrorPercent）
        // * 每一段出發時先只轉輪子、驅動馬達不出力；輪向誤差進到這個百分比就直接出發，不等完全對準
        // * 100% = 差 90°（輪子可以反轉，最多就差 90°），所以 5% = 4.5°、10% = 9°、20% = 18°
        // * 調大 = 早一點出發，但一開始會偏多一點；偏掉的由路徑修正（kPTranslation、Pedro 的 kTranslationP）拉回來
        // ! 不要小於 3%：輪子誤差 2° 以內就會停著不動（1-3-1 死區），門檻太小會每次都等到 kStartAlignMaxSec
        public static final double kStartAngleErrorPercent = 5.0;  // 單位 %，範圍 3 ~ 100
        public static final double kStartAlignedRad =
                Math.toRadians(90.0 * kStartAngleErrorPercent / 100.0);      // % → rad 只在這裡換算
        // ! 鎖死，不調：伺服壞掉永遠轉不到位，所以最多等這麼久就照樣出發（輪子沒對準的降速仍然有效）
        public static final double kStartAlignMaxSec = 0.6;        // 單位 s

        // 1-3 轉向（要調的 P / D / F 每顆 pod 各一組，見 2-6；公式見 TurnController）
        // 1-3-1 死區遲滯（鎖死，不調）：誤差小於 1° 停下來，之後超過 2° 才重新動
        public static final double kTurningDeadbandRad = Math.toRadians(1.0);   // 單位 rad（= 1°）
        public static final double kTurningLeaveRad = Math.toRadians(2.0);      // 單位 rad（= 2°）
        // 1-3-2 翻面遲滯（鎖死，不調）：誤差超過 90° + 15° 才改成「輪子轉另一邊、馬達反轉」
        // * 剛好轉 90° 時，沒有遲滯的話四輪會各選各的方向，車頭會被甩一下
        // * 只有平移時，輪子滾得越快門檻越高（半速以上是 90° + 60°，見 SwerveModule.shouldFlip）：
        // * 高速翻面要先把輪子煞停再反轉，往斜後方換方向會慢約 0.25 s
        public static final double kFlipHysteresisRad = Math.toRadians(15.0);   // 單位 rad（= 15°）
        // 1-3-3 轉向伺服規格（Axon 6 V：0.12 s / 60°）
        // * 轉速前饋用：目標輪向自己在轉時（邊走邊轉），要多給多少功率輪子才跟得上
        // * 0.318 是 2026-12-27 用網頁在實車量的（四顆起動功率 0.07、F 0.09）
        // ! 太大輪子會超前目標，太小會落後，邊走邊轉時整台車都會偏掉
        // ! F 加多少，這裡就要減多少（F 0.09 → 0.318、F 0.10 → 0.308）
        // * 網頁「量 F 與轉速前饋」會算：四顆的「2 × 轉到半速（250°/s）的功率 − F」取平均，再用「邊走邊轉」確認
        // TODO: 換伺服或電壓要改；用網頁重新量 kServoFullSpeedPower
        public static final double kServoMaxRadPerSec = Math.toRadians(60.0) / 0.12;   // 單位 rad/s（≈ 8.7）
        public static final double kServoFullSpeedPower = 0.318;                        // 單位 power，範圍 0 ~ 1
        public static final double kAnalogInputMaxVolts = 3.3;                  // 單位 V，Control Hub 類比輸入上限

        // 1-4 硬體寫入快取（analogMinVolts鎖死，不調）
        // 新功率與上次寫入的差距小於此值就不寫入，省 loop 時間
        public static final double kPowerCachingTolerance = 0.005;
        // ! 就算功率沒變，超過這個時間也要重寫一次：上一筆命令若在線上遺失，馬達會一直轉
        public static final double kPowerRefreshSec = 0.5;                      // 單位 s
    }

    // =====================================================================
    // 2. DriveConstants：底盤
    // =====================================================================

    public static final class DriveConstants {

        // 2-1 速度上限 = 馬達空轉 RPM / 60 × 齒輪比 × π × 輪徑（6000 RPM ≈ 2.09 m/s）
        // TODO: 換馬達要確認空轉轉速
        public static final double kMotorFreeSpeedRpm = 6000.0;
        public static final double kPhysicalMaxSpeedMetersPerSecond =
                kMotorFreeSpeedRpm / 60.0 * ModuleConstants.kDriveGearRatio
                        * Math.PI * ModuleConstants.kWheelDiameterMeters;

        // 2-2 底盤尺寸（輪子中心到輪子中心）
        // TODO: 換機器要重新量測
        public static final double kTrackWidthMeters = 0.1310 * 2;   // 左右輪距，單位 m
        public static final double kWheelBaseMeters = 0.1125 * 2;    // 前後輪距，單位 m

        // 2-2-1 四顆輪子相對車子中心的位置（順序 FL, FR, BL, BR；單位 m，x 往前、y 往左）
        public static final double[] kWheelXMeters = {
                +kWheelBaseMeters / 2, +kWheelBaseMeters / 2, -kWheelBaseMeters / 2, -kWheelBaseMeters / 2};
        public static final double[] kWheelYMeters = {
                +kTrackWidthMeters / 2, -kTrackWidthMeters / 2, +kTrackWidthMeters / 2, -kTrackWidthMeters / 2};

        // 2-2-2 最大旋轉角速度 = 線速度 / 輪子到中心距離
        public static final double kDriveBaseRadiusMeters =
                Math.hypot(kWheelBaseMeters / 2, kTrackWidthMeters / 2);
        public static final double kPhysicalMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxSpeedMetersPerSecond / kDriveBaseRadiusMeters;

        // 2-3 驅動前饋（12 V 下）：功率 = kS × sign(v) + kV × v
        // 用網頁「量起動功率」「量 kS、kV」量完抄回來
        // ! kS 沒量之前維持 0：Auto 最後幾公分、最後幾度，以及 heading hold 的小修正都可能推不動車
        // TODO: 填入前饋測試結果（kS 單位 power，範圍 0 ~ 1；kV 單位 power / (m/s)）
        public static final double kDriveKsPower = 0.066;
        public static final double kDriveKvPowerPerMps = 0.428;
        public static final double kMaxAchievableSpeedMps =
                (1.0 - kDriveKsPower) / kDriveKvPowerPerMps;         // 單位 m/s，12 V 全功率可達速度
        public static final double kMinAchievableSpeedMps = 0.1;     // 單位 m/s，低電壓時的下限，避免除以 0

        // 2-4 電壓補償（只補驅動馬達；Pedro 的補償在 PedroConstants 的 CompensatedSwerve）
        // TeleOp 關：全推 = 功率 1.0；Auto 開：同樣速度命令跑出同樣速度
        public static final boolean kTeleOpVoltageCompensation = false;
        public static final boolean kAutoVoltageCompensation = true;
        public static final double kNominalVoltageVolts = 12.0;      // 單位 V
        public static final double kLowBatteryVolts = 11.5;          // 單位 V：低於此值在畫面提醒換電池
        // 電壓多久讀一次（鎖死，不調）：每讀一次要多花 Hub 一個命令的時間，不必每圈讀
        public static final double kVoltageReadSec = 0.25;           // 單位 s

        // 2-5 Saved Preferences 檔名（各 pod 的 key 寫在 2-6）
        // ! 改了檔名或 key，Control Hub 上的舊存檔就讀不到，會退回 fallbackOffsetDeg
        public static final String kOffsetPrefsName = "SimpleSwerveOffsets";

        // 2-6 四顆 pod 的設定（順序 FL, FR, BL, BR，跟 kWheelXMeters 一致）
        //   驅動反轉：網頁「輪子方向」或 Test_2_AutoSetOffset，往後滾的那顆就反過來
        //   轉向反轉：從上往下看逆時針為正角度；絕對編碼器方向自動跟著轉向伺服
        //   minV / maxV：單位 V，用 Test_1_ServoDirection_Voltage 按住 RB 15 s、LB 15 s 抄下來，做兩次數字要一樣
        //   ! maxV 填太大，輪子經過 0°/360° 接縫時角度會少一段（多 0.07 V ≈ 8°），整圈角度也會不準
        //   ! 改了 minV / maxV 一定要重存輪子零點：存檔的零點是用舊的電壓範圍算的
        //   fallbackOffsetDeg：單位 deg，範圍 0 ~ 360，抄 Test_2_AutoSetOffset 顯示的值
        //                      （Saved Preferences 沒有存檔時才用）
        //   轉向增益：new PidfGains(P, D, F)，誤差以 rad 計（公式見 TurnController）
        //              F：網頁「量 F 與轉速前饋」量到輪子剛好會轉的功率 s
        //              s 在 0.03 ~ 0.08 → F 填 0.09；其他 → 填 s + 0.03
        //              ! F 一定要比 s 大：填得跟 s 一樣或更小，快到位時會推不動，到位慢很多
        //              P、D：網頁「調 P、D」會看到位時間與衝過頭，直接建議下一組數字
        // ! 如果輪子幾乎不轉，代表這台車的伺服要更大的功率才會動：先做調參網頁的「量 F 與轉速前饋」，不要直接加 P
        // TODO: 用調參網頁「量 F 與轉速前饋」在比賽地墊上量，把四顆的 F 換成這台車的實測值
        // TODO: 換機器要重新量測電壓範圍、校正方向與 offset、重新調轉向 PIDF
        public static final PodConfig kFrontLeftPod = new PodConfig("FL",
                "lf", "lfTurn", "lfTurnEncoder",
                /* 驅動反轉 */ true, /* 轉向反轉 */ true,
                /* minV, maxV */ 0.004, 3.197,
                /* fallbackOffsetDeg */ 134.7, "front_left_offset_rad",
                // ! F 不要比起動功率（實測 0.07）大太多：之前填 0.15，快到位時煞不住，會衝過頭
                new PidfGains(0.171, 0.0016, 0.09));

        public static final PodConfig kFrontRightPod = new PodConfig("FR",
                "rf", "rfTurn", "rfTurnEncoder",
                /* 驅動反轉 */ false, /* 轉向反轉 */ true,
                /* minV, maxV */ 0.002, 3.185,
                /* fallbackOffsetDeg */ 178.2, "front_right_offset_rad",
                new PidfGains(0.148, 0.0054, 0.089));

        public static final PodConfig kBackLeftPod = new PodConfig("BL",
                "lb", "lbTurn", "lbTurnEncoder",
                /* 驅動反轉 */ true, /* 轉向反轉 */ true,
                /* minV, maxV */ 0.006, 3.184,
                /* fallbackOffsetDeg */ 148.1, "back_left_offset_rad",
                new PidfGains(0.207, 0.0048, 0.087));

        public static final PodConfig kBackRightPod = new PodConfig("BR",
                "rb", "rbTurn", "rbTurnEncoder",
                /* 驅動反轉 */ false, /* 轉向反轉 */ true,
                /* minV, maxV */ 0.001, 3.192,
                /* fallbackOffsetDeg */ 244.0, "back_right_offset_rad",
                new PidfGains(0.14, 0.0047, 0.094));

        // 2-6-1 四顆一起（順序 FL, FR, BL, BR）
        public static final PodConfig[] kAllPods = {
                kFrontLeftPod, kFrontRightPod, kBackLeftPod, kBackRightPod};
    }

    // =====================================================================
    // 3. GyroConstants：Pinpoint、Control Hub IMU（可選）
    // =====================================================================

    public static final class GyroConstants {

        // 3-1 硬體名稱
        public static final String kPinpointName = "pinpoint";

        // 3-1-1 車頭方向用誰的：false = Pinpoint（預設），true = Control Hub 內建的 IMU
        // * 手動、自寫自動、Pedro、調參網頁都跟著這一個開關
        // * 選 true 時，Pinpoint 斷線車頭方向也不會歪；反過來 Hub IMU 讀不到會自動改回 Pinpoint
        // ! 只換車頭方向：位置與速度仍然來自 Pinpoint，所以 Pinpoint 還是要接，斷線時自動一樣會停車
        // ! 選 true 每圈會多讀一次 I2C，loop 會變慢
        // * 沒有寫 final：DesktopSim 檢查兩種都要跑；比賽程式不要在執行中改它
        public static boolean kUseControlHubImu = false;
        public static final String kControlHubImuName = "imu";
        // ! Control Hub 裝的方向填錯，車頭方向就會錯
        // * 用網頁「車頭方向」那一步選，會直接給下面這幾行，再用手把車頭往左轉 90° 確認
        // TODO: 換機器要照 Control Hub 實際裝的方向填（REV 標誌朝哪一面、USB 孔朝哪一面）
        public static final RevHubOrientationOnRobot.LogoFacingDirection kControlHubLogoFacing = RevHubOrientationOnRobot.LogoFacingDirection.UP;
        public static final RevHubOrientationOnRobot.UsbFacingDirection kControlHubUsbFacing = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

        // 3-2 Pinpoint 設定（SwerveSubsystem 與 PedroConstants 共用）
        // TODO: 換機器要重新確認輪型、offset、方向
        public static final GoBildaPinpointDriver.GoBildaOdometryPods kPinpointPodType =
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;

        // 3-2-1 pod offset：單位 mm，相對機器人中心；X pod 左正右負，Y pod 前正後負
        // * 2026-12-28 照 CAD 填：前後滾的 X 輪在中心右邊 150.04 mm；左右滾的 Y 輪在中心左邊 146 mm、前後剛好對齊中心
        // ! Y 輪往左的 146 mm 不用填：Pinpoint 只需要 X 輪的左右距離、Y 輪的前後距離
        public static final double kPinpointXPodOffsetMm = -150.04;
        public static final double kPinpointYPodOffsetMm = 0.0;

        // 3-2-2 方向：用 OpMode「Test_3_Pinpoint」確認（推前 / 推左的位移是負的就改 REVERSED）
        public static final GoBildaPinpointDriver.EncoderDirection kPinpointXPodDirection =
                GoBildaPinpointDriver.EncoderDirection.FORWARD;
        public static final GoBildaPinpointDriver.EncoderDirection kPinpointYPodDirection =
                GoBildaPinpointDriver.EncoderDirection.FORWARD;

        // 3-3 讀取失敗與校正（鎖死，不調）
        public static final double kPoseLostSec = 0.2;               // 單位 s：連續讀不到這麼久 → 位置不可信，自動停車
        public static final double kImuCalibrateMinSec = 0.4;        // 單位 s：校正命令送出後至少等這麼久
        public static final double kImuCalibrateTimeoutSec = 1.0;    // 單位 s：最多等這麼久
    }

    // =====================================================================
    // 4. AutoConstants：自寫自動
    // =====================================================================

    public static final class AutoConstants {

        // 4-1 速度與角速度上限（鎖死，不調；每一段的速度在路徑裡用 .speed() 選）
        public static final double kDefaultSegmentSpeedMps =
                DriveConstants.kMaxAchievableSpeedMps * 0.7;                    // 單位 m/s（≈ 1.47），路徑沒寫速度時用
        public static final double kMaxAngularSpeedRadiansPerSecond =
                DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond * 0.5;  // 單位 rad/s（≈ 6）
        public static final double kMaxAngularAccelerationRadiansPerSecondSquared = 2.0 * Math.PI;   // 單位 rad/s²

        // 4-2 要調的 5 個（網頁「自寫自動」那一章，順序：1 加速度 → 3 平移 → 2 減速度 → 4 朝向 → 5 彎道）
        // ! 先量好 kS、kV（2-3）再調這裡；順序反過來會白調
        // ! 平移 kP 要在減速度前面：kP 不對時也會衝過頭，會誤以為是煞車太急
        // TODO: 換機器（重量、輪胎、重心）要重新調
        //   1. 加速度：60 in 直線。起步打滑、翹頭 → 降
        public static final double kMaxAccelerationMetersPerSecondSquared = 2.5;   // 單位 m/s²
        //   2. 減速度：60 in 直線。煞車點頭、衝過頭 > 1 cm → 降
        public static final double kMaxDecelMetersPerSecondSquared = 2.0;          // 單位 m/s²
        //   3. 平移 kP：24 in 直線。衝過頭 → 降；停不進 1 cm → 升。通常 4 ~ 5，網頁自動調會試 3 ~ 7
        public static final double kPTranslation = 5.0;                            // 單位 (m/s) / m
        //   4. 朝向 kP：原地 90°、24 in + 180°。誤差 > 1.5° → 升；車頭來回晃 → 降。通常 4 ~ 6，網頁自動調會試 2 ~ 8
        public static final double kPThetaController = 5.0;                        // 單位 (rad/s) / rad
        //   5. 彎道加速度：S 曲線、折線。彎道往外滑 > 2 cm → 降
        public static final double kMaxLateralAccelMps2 = 2.0;                     // 單位 m/s²，越小彎道越慢

        // 4-3 到點判定（鎖死，不調）：位置、朝向都在容許內，而且車子幾乎停住，維持 kSettleTimeSec
        public static final double kPositionToleranceMeters = 0.02;              // 單位 m
        public static final double kHeadingToleranceRad = Math.toRadians(2.0);   // 單位 rad（= 2°）
        public static final double kSettleTimeSec = 0.15;                        // 單位 s

        // 4-3-1 死區（鎖死，不調）：誤差小於此值就停止出力
        // ! 死區一定要小於 4-3 的容許值，不然永遠不算到點
        public static final double kPositionDeadbandMeters = 0.005;              // 單位 m
        public static final double kHeadingDeadbandRad = Math.toRadians(0.5);    // 單位 rad（= 0.5°）

        // 4-4 逾時（鎖死，不調）
        //   尾端逾時：已經在終點旁邊、車子不動了，還是沒進容許範圍 → 再等這麼久就換下一段
        //   段逾時（被擋住保護）：超過「（預估時間 + 尾端逾時）× 倍數 + 額外秒數」就強制換下一段
        public static final double kPathEndTimeoutSec = 0.5;         // 單位 s
        public static final double kSegmentTimeoutScale = 2.0;       // 無單位，≥ 1
        public static final double kSegmentTimeoutExtraSec = 1.0;    // 單位 s

        // 4-5 控制迴圈（鎖死，不調）
        public static final double kMaxControlDtSec = 0.05;          // 單位 s，dt 上限，避免卡頓時一口氣跳太多
    }

    // =====================================================================
    // 5. OIConstants：TeleOp 操作
    // =====================================================================

    public static final class OIConstants {

        // 5-1 搖桿死區：絕對值小於此值視為 0
        public static final double kDeadband = 0.08;

        // 5-2 平移 / 旋轉的平順限制（公式見 JoystickDrive）：只有 5-2-1 起步打滑或翹頭才改，其他鎖死
        //   放開搖桿永遠立刻煞車，這裡只管「起步」與「換方向」
        // 5-2-1 換方向與起步的加速度上限：不能超過輪胎抓地力（約 8 ~ 9），超過只會打滑或翹起來
        // * 直線起步慢不是這個值造成的：不到 0.1 s 就滿功率，之後是馬達越接近極速越沒力，再加大也沒差
        // ! 起步打滑或翹頭 → 降到 5.0；重心很低又覺得轉彎鈍 → 升到 7.5（模擬中全速反向會開始有翹起的風險）
        // ! 全速反向（前 → 後）時翹起 → 降這個
        // ! 全速轉彎（前 → 左右）時翹起 → 降這個沒有用（那是輪胎側面煞車的力道），要把重的東西往下放，重心大約低於 12 cm
        // TODO: 換機器（重心高度、重量、輪胎）要重新確認
        public static final double kTeleMaxAccelMps2 = 7.0;                        // 單位 m/s²
        // 5-2-2 驅動馬達的反應延遲（鎖死，不調）：加速時多給「加速度 × 此時間」的速度，車子才跟得上
        // ! 自寫自動（PathFollower）起步也用這個值
        public static final double kDriveLagSec = 0.25;                            // 單位 s
        // 5-2-3 旋轉反打（鎖死，不調）：車子還在往另一邊快轉時先煞車，慢於此角速度才開始反推（避免四顆馬達同時逆轉把電壓拉垮）
        public static final double kTeleMaxReverseLeadRadPerSec = 8.0;             // 單位 rad/s

        // 5-3 dpad 調速：速度 = 搖桿 × (百分比 / 100) × 物理最高速度（2-1、2-2-2）
        //   dpad 右 / 左：平移 ± 一格；按住 RB 再按 dpad 右 / 左：旋轉 ± 一格
        //   * 邊走邊轉時走路優先，旋轉會再慢一些（見 JoystickDrive 2-5-1）
        public static final double kDriveSpeedStartPercent = 100.0;  // 平移開場百分比
        public static final double kTurnSpeedStartPercent = 100.0;   // 旋轉開場百分比
        public static final double kSpeedStepPercent = 10.0;         // 每按一下加減幾 %
        public static final double kSpeedMinPercent = 10.0;          // 最低 %
        public static final double kSpeedMaxPercent = 100.0;         // 最高 %

        // 5-4 Heading hold：放開旋轉搖桿後鎖住當下車頭方向
        //   只調 kP（網頁「鎖車頭」）；最大角速度、容許誤差、鎖定條件鎖死
        //   ! 跟 4-2 的 kPThetaController、Pedro 的 kHeadingP 是三個不同的值，不要互抄
        //   車頭左右擺 → 降 kP；被撞歪拉不回來 → 升 kP。通常 2 ~ 5，網頁自動調會試 1.5 ~ 8
        public static final boolean kHeadingHoldEnabledDefault = true;   // 開場預設開啟，按 B 關閉
        public static final double kHeadingHoldP = 5.0;                   // 單位 (rad/s) / rad
        public static final double kHeadingHoldMaxAngularSpeedRadiansPerSecond = Math.PI;   // 單位 rad/s
        public static final double kHeadingHoldToleranceDeg = 1.5;        // 單位 deg，誤差小於此值不修正
        public static final double kHeadingHoldToleranceRad =
                Math.toRadians(kHeadingHoldToleranceDeg);                  // deg → rad 只在這裡換算
        // 放開搖桿後，等車子轉得夠慢才鎖住方向；一直沒慢下來最多等 kHeadingHoldMaxWaitSec
        // * 太早鎖（車子還在轉）會先滑過頭再彈回來
        public static final double kHeadingHoldEngageRadPerSec = 0.2;     // 單位 rad/s
        public static final double kHeadingHoldMaxWaitSec = 1.0;          // 單位 s
    }

    // =====================================================================
    // 6. TeleOpStartConstants：TeleOp 起始位置
    // =====================================================================

    public static final class TeleOpStartConstants {

        // 6-1 起始位置（Pedro 座標，單位 in / deg；SwerveSubsystem 建構子換算一次）
        // TODO: 自動階段停車點固定後，填入自動結束時的位置
        public static final double kStartXInches = 0.0;
        public static final double kStartYInches = 0.0;
        public static final double kStartHeadingDeg = 0.0;           // 單位 deg，範圍 -180 ~ 180

        // 6-2 Auto → TeleOp 位置交接（SwerveSubsystem 第 7 區）：存值沒過期就用它，否則用 6-1
        public static final boolean kUseAutoEndPose = true;
        public static final double kAutoPoseValidSec = 120.0;        // 單位 s

        // 6-3 駕駛視角：搖桿往前對應的場地朝向（單位 deg，範圍 -180 ~ 180）
        // 6-3-1 比賽用：手動在 INIT 按 X（藍）/ B（紅）選；只有接續自動的位置時才用，之後可按 A 重設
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
     * SwerveSubsystem 與 PedroConstants 用同一份，兩邊的參數才不會不一樣
     * ! 編碼器方向一律跟著轉向伺服（turnServoReversed），不一致的話輪子會一直轉不停
     */
    public static final class PodConfig {

        // 7-1 名稱（要跟 Robot Configuration 一致）
        public final String podName;             // pod 代號（telemetry 用，例如 "FL"）
        public final String driveMotorName;
        public final String turnServoName;
        public final String turnEncoderName;

        // 7-2 方向
        public final boolean driveMotorReversed;
        public final boolean turnServoReversed;

        // 7-3 絕對編碼器
        public final double analogMinVolts;      // 單位 V，量到的最低電壓 = 0°
        public final double analogMaxVolts;      // 單位 V，量到的最高電壓 = 360°
        public final double fallbackOffsetDeg;   // 單位 deg，範圍 0 ~ 360，Saved Preferences 沒有值時用
        public final String offsetPrefKey;       // Saved Preferences 的 key（存 rad，結尾 _rad）

        // 7-4 轉向 PIDF
        public final PidfGains turnPidf;

        public PodConfig(String podName,
                         String driveMotorName, String turnServoName, String turnEncoderName,
                         boolean driveMotorReversed, boolean turnServoReversed,
                         double analogMinVolts, double analogMaxVolts,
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
            this.fallbackOffsetDeg = fallbackOffsetDeg;
            this.offsetPrefKey = offsetPrefKey;
            this.turnPidf = turnPidf;
        }
    }

    // =====================================================================
    // 8. PidfGains：轉向增益（數值填在 2-6，公式見 TurnController）
    // =====================================================================

    /**
     * 誤差一律以 rad 計
     *   kP  power / rad       離目標越遠推越用力；太大會衝過頭來回擺
     *   kD  power / (rad/s)   煞車，擋住衝過頭；大約是 kP 的 0.03 倍，太大會提早煞車、到得慢（網頁自動調最多試到 0.1 倍）
     *   kF  power，範圍 0 ~ 1  比伺服「剛好轉得動」的功率再多一點：用調參網頁量，不是憑感覺調
     */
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
