package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.Swerve_TeleOp_twoShooter;
import org.firstinspires.ftc.teamcode.robot.config.RobotConfig;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PodConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;

/**
 * 雙砲台車的全部參數
 * 分區：1. 輪子與轉向伺服　2. 尺寸、速度、pod　3. 里程計與 IMU　4. 自寫自動　5. 手動手感　6. Pedro　7. 進球　8. 飛輪　9. 瞄準　10. 砲台　11. 相機　12. 自動射球
 * ! 標了「鎖死，不調」的值各車共用，在 Constants、SubsystemConstants、PedroConstants 裡
 */
public final class twoShooter_Constants extends RobotConfig {

    public twoShooter_Constants() {
        opModes.add(Swerve_TeleOp_twoShooter.class);   // 只有這台車的選單看得到

        // =====================================================================
        // 1. 底盤：輪子與轉向伺服
        // =====================================================================
        // 1-1 驅動輪
        // ! 驅動馬達沒有裝 encoder，輪徑與齒輪比只用來算理論最高速度（2-1）
        // TODO: 換機器要重新確認輪徑與齒輪比
        module.kWheelDiameterMeters = 0.050;
        module.kDriveGearRatio = 1.0 / 7.5;    // 輪子轉數 / 馬達轉數
        // 1-3-3 轉向伺服規格（Axon 6 V：0.12 s / 60°）
        // TODO: 換伺服或電壓要改
        module.kServoMaxRadPerSec = Math.toRadians(60.0) / 0.12;   // ≈ 8.7

        // =====================================================================
        // 2. 底盤：尺寸、速度、四顆 pod
        // =====================================================================
        // 2-1 速度上限 = 馬達空轉 RPM / 60 × 齒輪比 × π × 輪徑（6000 RPM ≈ 2.09 m/s）
        // TODO: 換馬達要確認空轉轉速
        drive.kMotorFreeSpeedRpm = 6000.0;
        // 2-2 底盤尺寸（輪子中心到輪子中心）
        // TODO: 換機器要重新量測
        drive.kTrackWidthMeters = 0.1310 * 2;   // 左右輪距，單位 m
        drive.kWheelBaseMeters = 0.1125 * 2;    // 前後輪距，單位 m
        // 2-2-2 車身外框（含最外面的保險桿）：模擬器畫多大、離牆多近、TeleOp 起點都用它
        // TODO: 用捲尺量實車；現在是 CAD 底盤板的 33.2 × 33.2 cm，不含伸出去的機構
        drive.kRobotLengthMeters = 0.332;       // 前後，單位 m
        drive.kRobotWidthMeters = 0.332;        // 左右，單位 m
        // 2-3 驅動前饋（12 V 下）：功率 = kS × sign(v) + kV × v
        // ! kS 沒量之前維持 0：Auto 最後幾公分、最後幾度，以及 heading hold 的小修正都可能推不動車
        // TODO: 填入前饋測試結果（kS 單位 power，範圍 0 ~ 1；kV 單位 power / (m/s)）
        drive.kDriveKsPower = 0.082;
        drive.kDriveKvPowerPerMps = 0.436;
        // 2-4 電壓補償（只補驅動馬達）
        drive.kTeleOpVoltageCompensation = false;
        drive.kAutoVoltageCompensation = true;
        // 2-6 四顆 pod 的設定（順序 FL, FR, BL, BR，跟 kWheelXMeters 一致）
        // ! maxV 填太大，輪子經過 0°/360° 接縫時角度會少一段（多 0.07 V ≈ 8°），整圈角度也會不準
        // ! 改了 minV / maxV 一定要重存輪子零點：存檔的零點是用舊的電壓範圍算的
        // 半速功率：單位 power，範圍 0 ~ 1，輪子轉到 250°/s 要多少功率
        // ! 太大輪子會超前目標，太小會落後，邊走邊轉時整台車都會偏掉
        // fallbackOffsetDeg：單位 deg，範圍 0 ~ 360，Control Hub 沒有存檔時才用
        // PidfGains(P, D, F)：F 看「剛好會轉的功率 s」，s 在 0.03 ~ 0.08 填 0.09，其他填 s + 0.03
        // ! F 一定要比 s 大，不然快到位時推不動；但大太多會煞不住、衝過頭（實測 s = 0.07 時填 0.15 就會）
        // ! 輪子幾乎不轉時，先用調參網頁「量 F 與轉速前饋」，不要直接加 P
        // TODO: 用調參網頁「量 F 與轉速前饋」在比賽地墊上量，把四顆的 F 和半速功率換成這台車的實測值
        // TODO: 換機器要重新量測電壓範圍、校正方向與 offset、重新調轉向 PIDF
        drive.kFrontLeftPod = new PodConfig("FL",
                "lf", "lfTurn", "lfTurnEncoder",
                /* 驅動反轉 */ true, /* 轉向反轉 */ true,
                /* minV, maxV */ 0.004, 3.197,
                /* 半速功率 */ 0.223,
                /* fallbackOffsetDeg */ 21.4, "front_left_offset_rad",
                new PidfGains(0.15, 0.0016, 0.09));
        drive.kFrontRightPod = new PodConfig("FR",
                "rf", "rfTurn", "rfTurnEncoder",
                /* 驅動反轉 */ false, /* 轉向反轉 */ true,
                /* minV, maxV */ 0.002, 3.185,
                /* 半速功率 */ 0.257,
                /* fallbackOffsetDeg */ 259.8, "front_right_offset_rad",
                new PidfGains(0.148, 0.0048, 0.08));
        drive.kBackLeftPod = new PodConfig("BL",
                "lb", "lbTurn", "lbTurnEncoder",
                /* 驅動反轉 */ true, /* 轉向反轉 */ true,
                /* minV, maxV */ 0.006, 3.184,
                /* 半速功率 */ 0.214,
                /* fallbackOffsetDeg */ 317.1, "back_left_offset_rad",
                new PidfGains(0.145, 0.0056, 0.09));
        drive.kBackRightPod = new PodConfig("BR",
                "rb", "rbTurn", "rbTurnEncoder",
                /* 驅動反轉 */ false, /* 轉向反轉 */ true,
                /* minV, maxV */ 0.001, 3.192,
                /* 半速功率 */ 0.223,
                /* fallbackOffsetDeg */ 351.3, "back_right_offset_rad",
                new PidfGains(0.14, 0.0047, 0.09));

        // =====================================================================
        // 3. 里程計與 IMU
        // =====================================================================
        // 3-1 硬體名稱
        gyro.kPinpointName = "pinpoint";
        // 3-1-1 車頭方向用誰的：false = Pinpoint（預設），true = Control Hub 內建的 IMU
        // ! 只換車頭方向：位置與速度仍然來自 Pinpoint，所以 Pinpoint 還是要接，斷線時自動一樣會停車
        // ! 選 true 每圈會多讀一次 I2C，loop 會變慢
        gyro.kUseControlHubImu = false;
        gyro.kControlHubImuName = "imu";
        // ! Control Hub 裝的方向填錯，車頭方向就會錯
        // TODO: 換機器要照 Control Hub 實際裝的方向填（REV 標誌朝哪一面、USB 孔朝哪一面）
        gyro.kControlHubLogoFacing = RevHubOrientationOnRobot.LogoFacingDirection.UP;
        gyro.kControlHubUsbFacing = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
        // 3-2 Pinpoint 設定
        // TODO: 換機器要重新確認輪型、offset、方向
        gyro.kPinpointPodType = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
        // 3-2-1 pod offset：單位 mm，相對機器人中心；X pod 左正右負，Y pod 前正後負
        // ! Y 輪往左的 146 mm 不用填：Pinpoint 只需要 X 輪的左右距離、Y 輪的前後距離
        gyro.kPinpointXPodOffsetMm = -150.04;
        gyro.kPinpointYPodOffsetMm = 0.0;
        // 3-2-2 方向：推前 / 推左的位移是負的就改 REVERSED
        gyro.kPinpointXPodDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;
        gyro.kPinpointYPodDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;

        // =====================================================================
        // 4. 自寫自動
        // =====================================================================
        // 4-2 要調的 5 個（網頁「自寫自動」那一章，順序：3 平移 → 1 加速度、2 減速度（同一步）→ 4 朝向 → 5 彎道）
        // ! 先量好 kS、kV（2-3）再調這裡；順序反過來會白調
        // ! 平移 kP 要在加、減速度前面：kP 不對時也會衝過頭，會誤以為是煞車太急
        // TODO: 換機器（重量、輪胎、重心）要重新調
        // 1. 加速度：起步打滑、翹頭 → 降
        auto.kMaxAccelerationMetersPerSecondSquared = 2.5;
        // 2. 減速度：煞車點頭、衝過頭 > 1 cm → 降
        auto.kMaxDecelMetersPerSecondSquared = 2.0;
        // 3. 平移 kP：衝過頭 → 降；停不進 1 cm → 升。通常 4 ~ 5，網頁自動調會試 3 ~ 7
        auto.kPTranslation = 5.6;                            // 單位 (m/s) / m
        // 4. 朝向 kP：誤差 > 1.5° → 升；車頭來回晃 → 降。通常 4 ~ 6，網頁自動調會試 2 ~ 8
        auto.kPThetaController = 7.7;                        // 單位 (rad/s) / rad
        // 5. 彎道加速度：彎道往外滑 > 2 cm → 降
        auto.kMaxLateralAccelMps2 = 1.0;

        // =====================================================================
        // 5. 手動手感
        // =====================================================================
        // 5-1 搖桿死區：絕對值小於此值視為 0
        oi.kDeadband = 0.08;
        // 5-2 平移 / 旋轉的平順限制：只有 5-2-1 起步打滑或翹頭才改，其他鎖死
        // 5-2-1 換方向與起步的加速度上限：不能超過輪胎抓地力（約 8 ~ 9），超過只會打滑或翹起來
        // ! 起步打滑或翹頭 → 降到 5.0；重心很低又覺得轉彎鈍 → 升到 7.5（模擬中全速反向會開始有翹起的風險）
        // ! 全速反向（前 → 後）時翹起 → 降這個
        // ! 全速轉彎（前 → 左右）或放開時翹起 → 調 kTeleMaxDecelMps2
        // TODO: 換機器（重心高度、重量、輪胎）要重新確認
        oi.kTeleMaxAccelMps2 = 7.0;
        // ! 煞車、反向、急轉時抬頭 → 調小這個（2 ~ 9 m/s²，可在手動即時調整頁拉）
        // TODO: 換機器（重心高度、重量、輪胎）要重新確認
        oi.kTeleMaxDecelMps2 = 5.0;
        // 5-2-1-1 起步推力上限：驅動馬達的電流 ≈ 這個 × 堵轉電流，全速行駛不受影響
        // ! 起步時電壓掉太多（13 V 掉到 10 V）、螢幕閃或 Hub 重開 → 降；覺得起步太慢 → 升。範圍 0.3 ~ 1
        // TODO: 換機器（重量、電池）要重新確認
        oi.kTeleMaxPushPower = 0.7;
        // 5-3 dpad 調速：速度 = 搖桿 × (百分比 / 100) × 12 V 全功率可達速度（kMaxAchievableSpeedMps）
        oi.kDriveSpeedStartPercent = 100.0;  // 平移開場百分比
        oi.kTurnSpeedStartPercent = 100.0;   // 旋轉開場百分比
        oi.kSpeedStepPercent = 10.0;         // 每按一下加減幾 %
        oi.kSpeedMinPercent = 10.0;          // 最低 %
        oi.kSpeedMaxPercent = 100.0;         // 最高 %
        // 5-4 Heading hold：放開旋轉搖桿後鎖住當下車頭方向
        // ! 跟 4-2 的 kPThetaController、Pedro 的 kHeadingP 是三個不同的值，不要互抄
        // 車頭左右擺 → 降 kP；被撞歪拉不回來 → 升 kP。通常 2 ~ 5，網頁自動調會試 1.5 ~ 8
        oi.kHeadingHoldEnabledDefault = true;   // 開場預設開啟，按 B 關閉
        oi.kHeadingHoldP = 5.0;                   // 單位 (rad/s) / rad
        oi.kHeadingHoldMaxAngularSpeedRadiansPerSecond = Math.PI;
        oi.kHeadingHoldToleranceDeg = 1.5;        // 誤差小於此值不修正

        // =====================================================================
        // 6. Pedro
        // =====================================================================
        // 3-1 要調的數字：現在是起始值，照調參網頁「Pedro」那一章做完後替換
        // 3-1-0 車子本身的能力：用量的，量到多少就填多少
        pedro.kMaxSpeedInPerSec = 52.1;        // TODO: 全速能跑多快，單位 in/s（網頁「最高速與滑行」會量）
        pedro.kNaturalDecelInPerSec2 = 145.8;   // TODO: 放掉油門後慢下來的減速度，單位 in/s²（網頁「最高速與滑行」會量）
        pedro.kBrakeDelaySec = 0.101;          // TODO: 前進煞車的延遲，單位 s，不能是 0（網頁「煞車距離」會量）
        pedro.kBrakeDecelInPerSec2 = 180.0;     // TODO: 前進煞車的減速度，單位 in/s²（網頁「煞車距離」會量）
        pedro.kTurnBrakeDelaySec = 0.072;      // TODO: 旋轉煞車的延遲，單位 s（網頁「煞車距離」會量）
        pedro.kTurnBrakeDecelRadPerSec2 = 75.1;   // TODO: 旋轉煞車的減速度，單位 rad/s²（網頁「煞車距離」會量）
        pedro.kTranslationP = 0.3;             // TODO: 偏 1 in 用多少功率拉回來，單位 power/in（測試「跟到點、停穩」試）
        // ! kHeadingP 太大輪子會左右抖：伺服轉輪子約慢 0.1 s，車頭修太兇就來回擺
        // ! 但不能只看模擬就調小：1.5 比較不抖，可是全速過急彎會衝過終點 20 cm 以上，要用實車試
        pedro.kHeadingP = 3.6;                 // TODO: 歪 1 rad 用多少功率轉回來，單位 power/rad（測試「跟到點、停穩」試）
        // 3-1-1 Foresight 選項：下面都是官方預設值
        pedro.kHeadingDriveRatio = 0.5;                  // 轉車頭與前進誰優先，範圍 0 ~ 1，越大越先轉車頭
        pedro.kBrakeAtEnd = true;                       // true = 到終點前主動煞車
        pedro.kTranslationalDeviationToleranceIn = 2.5;  // 偏離超過這個就先修位置
        pedro.kHeadingDeviationToleranceDeg = 11.25;     // 單位 deg，範圍 0 ~ 180：歪超過這個就先修車頭
        pedro.kCosineScale = false;                     // true = 偏離超過容許值 2 倍時，先停止前進、只做修正

        // =====================================================================
        // 7. 進球
        // =====================================================================
        // TODO: 換機器要重新確認名稱與方向
        intake.kInstalled = true;                        // false = 這台沒有進球機構
        intake.kRollerName = "intake 1";       // 吸球
        intake.kFeederName = "intake 2";       // 把球送進飛輪
        intake.kRollerDirection = DcMotorSimple.Direction.REVERSE;
        intake.kFeederDirection = DcMotorSimple.Direction.FORWARD;
        // 2-1 功率（範圍 0 ~ 1，方向在 Intake.Mode）
        intake.kIdleRollerPower = 0.4;        // 沒按鍵時慢轉，讓球不會掉出來
        intake.kIntakeRollerPower = 1.0;      // 吸球
        intake.kShootFeederPower = 1.0;       // 射球時送球輪；越小，每顆球隔越久
        // 2-2 鏟花（位置型伺服）
        // TODO: 換機器要重新確認名稱，並量兩個位置
        // ! NaN = 還沒量，程式不會動它
        intake.kRakeName = "rake";
        intake.kRakeUpPosition = Double.NaN;    // 收起時的 position，範圍 0 ~ 1
        intake.kRakeDownPosition = Double.NaN;  // 放下時的 position，範圍 0 ~ 1

        // =====================================================================
        // 8. 飛輪
        // =====================================================================
        flywheel.kInstalled = true;                      // false = 這台沒有飛輪
        // TODO: 換機器要重新確認名稱、方向與編碼器格數
        flywheel.kMotorName = "shooter";
        flywheel.kDirection = DcMotorSimple.Direction.REVERSE;
        // TODO: 雙砲台第二座的名稱與方向是暫定的，接好後確認
        flywheel.kSecondMotorName = "shooter2";
        flywheel.kSecondDirection = DcMotorSimple.Direction.REVERSE;
        flywheel.kTicksPerRev = 28.0;             // 馬達編碼器一圈的格數
        // 3-1 馬達內建的轉速 PIDF（SDK 自己的單位：32767 = 全功率，誤差與目標用 格/s 計）
        // TODO: 換飛輪或馬達要重調
        flywheel.kP = 130.0;
        flywheel.kI = 0.0;
        flywheel.kD = 0.0;
        flywheel.kF = 12.88;
        // 3-2 轉速跟目標差這麼多以內，就算可以射球
        flywheel.kReadyToleranceRpm = 100.0;
        // 3-3 距離 → 轉速（兩個陣列格數要一樣，距離由小到大；用「實測」量）
        // 最少填最近、最遠兩格，中間照拋物線補；中間不準就在那裡多量一格
        // ! 超出表格範圍時固定用頭尾的轉速，不會往外推算
        flywheel.kDistanceInches = new double[]{22.4, 48.8, 72.6};
        flywheel.kRpm = new double[]{2800, 3400, 4000};
        // 單砲台、雙砲台 A、雙砲台 B 各一份，互不影響（上面那兩行是單砲台的）
        // TODO: 雙砲台 A、B 自己的表，雙砲台模式用「實測」選哪一座量
        flywheel.kPairADistanceInches = new double[]{22.4, 48.8, 72.6};
        flywheel.kPairARpm = new double[]{2800, 3400, 4000};
        flywheel.kSecondDistanceInches = new double[]{22.4, 48.8, 72.6};
        flywheel.kSecondRpm = new double[]{2800, 3400, 4000};
        // 角度修正：查完距離表再加多少 RPM。角度 = 站在車子面向籃框，車子偏哪一邊（正前方 0、偏左為正），兩格中間直線補
        // TODO: 實車量：同一距離換角度射，跟正前方差多少就填多少；換籃框或射手要重量
        flywheel.kAngleDeg = new double[]{-60.0, -30.0, 0.0, 30.0, 60.0};   // 單位 deg，由小到大
        flywheel.kAngleRpm = new double[]{0.0, 0.0, 0.0, 0.0, 0.0};         // 單砲台；範圍 -500 ~ 500
        flywheel.kPairAAngleRpm = new double[]{0.0, 0.0, 0.0, 0.0, 0.0};    // 雙砲台 A；範圍 -500 ~ 500
        flywheel.kSecondAngleRpm = new double[]{0.0, 0.0, 0.0, 0.0, 0.0};   // 雙砲台 B；範圍 -500 ~ 500
        // 全部都射太短 → 加；太遠 → 減；只有某個距離不準才改上面的表
        flywheel.kRpmOffset = 0.0;                // 範圍 -500 ~ 500
        // 3-5 用掉速數射了幾顆
        // TODO: 實車看「飛輪實測」的曲線，設成每顆掉速的一半左右
        // ! 太小：轉速抖動也算一顆；太大：一直數不到，每次都等到逾時
        flywheel.kShotDropRpm = 200.0;            // 掉這麼多算射出一顆，範圍 100 ~ 600
        flywheel.kShotRecoverRpm = 100.0;         // 從最低點回升這麼多，才開始數下一顆

        // =====================================================================
        // 9. 瞄準
        // =====================================================================
        // 邊跑邊射的補償：往車子移動方向偏 = 調大；往反方向偏 = 調小；0 = 不補償
        // TODO: 用手機慢動作量球從出口到進框的時間
        // * 只填這一個距離的，其他距離照「距離 ÷ 轉速」換算（固定仰角時飛行時間就跟它成正比）：近的短、遠的長
        aim.kBallFlightSec = 0.6;            // 估計值，範圍 0 ~ 1.5
        aim.kBallFlightInches = 48.8;        // 上面那個時間是離多遠時量的
        // 4-5 雙砲台瞄哪裡：true = 雙點（截面積中心左右各一點），false = 單點（都瞄截面積中心）
        // ! 兩座共用一顆送球輪，球會一起出去：單點時兩顆球可能在籃框前相撞
        aim.kPairTwoPoints = true;
        aim.kPairGapInches = 5.4;            // 單位 in，範圍 0 ~ 10（5.4 = 1.5 顆大球）：雙點時兩點隔多遠（離中心各一半）；越大越靠近開口邊緣

        // =====================================================================
        // 10. 砲台
        // =====================================================================
        turret.kCount = 2;                               // 砲台幾座：0、1、2；要跟最上面的手動程式一致（雙炮 = 2）
        // 6-1 共用
        // TODO: 換機器要重新確認
        turret.kType = TurretConstants.Type.CR;
        turret.kServoName = "turn";
        turret.kDirection = 1.0;               // 伺服正方向：逆時針 +1，順時針 -1
        turret.kOffsetXInches = -1.5;           // 砲台轉軸相對車子中心（前為正）
        turret.kOffsetYInches = 0.0;            // 同上（左為正）
        // TODO: 實車試射後填；每個方向都往同一邊偏同樣多才調這個
        turret.kAngleTrimDeg = 0.0;             // 單位 deg，範圍 -15 ~ 15：球偏右 → 加；偏左 → 減
        turret.kReadyToleranceDeg = 3.0;        // 差這麼多以內算瞄準了，要比 kDeadbandDeg 大
        // 6-2 SERVO 型
        turret.kGearRatio = 10.0 / 11.0;        // 砲台齒數 / 伺服齒數
        // TODO: 換伺服要重量：正前方準、轉越多偏越多才調這個
        turret.kServoRangeDeg = 350.0;          // 單位 deg，範圍 280 ~ 400，position 0 → 1 伺服轉多少：砲台轉不夠 → 減；轉過頭 → 加
        // TODO: 用手機慢動作量砲台轉 180° 花多久
        turret.kServoSpeedDegPerSec = 300.0;    // 估計值，範圍 100 ~ 600：還沒轉到就射 → 減
        // TODO: 換機器要重量：即時調整「砲台」選「量伺服」，量法見 README 第 5 節
        turret.kCenterPosition = 0.27;          // 砲台朝正前方時的 position
        // ! 0 ~ 1 = 還沒量，程式會讓伺服轉到底，可能扯到線或撞到
        turret.kMinPosition = 0.0;              // 範圍 0 ~ 1：線還沒拉緊的最小 position
        turret.kMaxPosition = 1.0;              // 範圍 0 ~ 1：線還沒拉緊的最大 position
        // TODO: 實車確認；邊跑時砲台落後就調大，超前就調小
        turret.kServoLeadSec = 0.08;            // 估計值
        // 6-3 CR 型：編碼器
        // TODO: 量實際的最低、最高電壓；正前方用調參網頁的「砲台」那一章記
        turret.kEncoderName = "turnEncoder";
        turret.kAnalogMinVolts = 0.0;           // 對應 0°
        turret.kAnalogMaxVolts = 3.3;           // 對應 360°
        turret.kEncoderDirection = 1.0;         // 逆時針轉時角度變大 +1，變小 -1
        turret.kEncoderOffsetDeg = 0.0;         // 單位 deg，範圍 0 ~ 360：朝正前方時的原始角度，0 = 還沒記
        // ! 編碼器在伺服裡 = kGearRatio；直接裝在砲台上 = 1.0。填錯會轉越多偏越多
        turret.kEncoderGearRatio = turret.kGearRatio;  // 砲台轉一圈，編碼器轉幾圈
        // ! 不用量，是線最多能繞多少：超過就往回轉一整圈（540° → 180°）。線比較短才改小；填 -180、180 = 只在「開機位置」左右各 170° 內轉
        // ! 換程式會記得線繞了幾圈，Control Hub 重開就忘記：開機時砲台要在正前方附近、線是鬆的
        turret.kMinAngleDeg = -540.0;           // 單位 deg，範圍 -720 ~ -30
        turret.kMaxAngleDeg = 540.0;            // 單位 deg，範圍 30 ~ 720
        // 6-4 CR 型：控制（誤差以 rad 計）
        // TODO: 模擬用的起始值，裝上車後用調參網頁「砲台」那一章重調
        turret.kP = 1.6;                        // power / rad（= 0.028 power / deg）
        turret.kD = 0.085;                      // power / (rad/s)
        turret.kF = 0.05;                       // power，範圍 0 ~ 1：剛好推得動的功率
        // TODO: 用調參網頁「砲台」那一章量出來再填
        turret.kV = 0.085;                      // power / (rad/s)
        turret.kMaxPower = 1.0;                 // 範圍 0.1 ~ 1：衝過頭會拉到線就調小
        turret.kDeadbandDeg = 1.5;              // 單位 deg，範圍 0.5 ~ 2.5：停著會抖就調大，停不準就調小
        // 6-6 雙砲台車：A 在前、B 在後，種類跟 kType 一樣；兩端、全程、提前量、增益兩座共用
        // TODO: B 的伺服名稱、方向、正前方，和兩座的前後位置都是暫定的，要實車量
        // TODO: 實車試射後填；A、B 各修各的，單砲台用 6-1 的 kAngleTrimDeg
        turret.kPairAAngleTrimDeg = 0.0;         // 單位 deg，範圍 -15 ~ 15：A 的球偏右 → 加；偏左 → 減
        turret.kSecondAngleTrimDeg = 0.0;       // 單位 deg，範圍 -15 ~ 15：B 的球偏右 → 加；偏左 → 減
        turret.kSecondCenterPosition = 0.27;    // B 朝正前方時的 position，範圍 0 ~ 1
        turret.kPairAOffsetXInches = 3.5;                // 雙砲台 A 轉軸前後位置（前為正）
        turret.kSecondOffsetXInches = -3.5;              // 雙砲台 B 轉軸前後位置
        turret.kSecondServoName = "turn2";
        turret.kSecondDirection = 1.0;          // B 的伺服正方向：逆時針 +1，順時針 -1
        // TODO: B 編碼器的名稱、方向、零點要實車量
        turret.kSecondEncoderName = "turnEncoder2";
        turret.kSecondEncoderDirection = 1.0;
        turret.kSecondEncoderOffsetDeg = 0.0;   // 單位 deg，範圍 0 ~ 360：B 朝正前方時的原始角度，0 = 還沒記

        // =====================================================================
        // 11. 相機
        // =====================================================================
        limelight.kName = "limelight";
        limelight.kBluePipeline = 0;
        limelight.kRedPipeline = 1;

        // =====================================================================
        // 12. 自動的射球與吸球（單位 s）
        // =====================================================================
        autoshot.kBallsPerShot = 4;                  // 數到幾顆就走下一段
        autoshot.kReadyTimeoutSec = 2.0;          // 飛輪、砲台一直沒到位，等這麼久就照樣射
        // TODO: 實車量射完 4 顆要多久
        autoshot.kFeedTimeoutSec = 2.5;           // 從開始送球算起，沒數滿也走下一段
        autoshot.kCollectWaitSec = 0.5;           // 到點後停著吸球
        autoshot.kIntakeOffDelaySec = 0.5;        // 第 1 段走完後多久改成 IDLE
        autoshot.kIntakeLeadSec = 0.5;            // 第 6 段結束前多久開始吸球
    }
}
