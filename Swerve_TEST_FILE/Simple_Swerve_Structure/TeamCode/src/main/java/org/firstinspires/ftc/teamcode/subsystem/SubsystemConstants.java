package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * 機構常數：進球、飛輪、砲台、瞄準、Limelight 的設定都在這裡（底盤的在 Swerve/Constants）
 *
 * 這個資料夾的機構都是「掛上去才會跑」：沒有 RegisterBehavior 就完全不會碰硬體。
 * 掛上之後也不會自己動，要呼叫開頭的命令才會出力。
 *
 * 手動已經全部掛上（Limelight 除外），按鍵與條件直接看 Swerve_TeleOp 的 Loop()。
 * 自動還沒掛，要用時照下面寫：
 *
 * <pre>
 *   // 寫在自動的 Init()，底盤建好之後；用 Pedro 的話，把 swerve 換成 follower
 *   AimTarget aim = new AimTarget(swerve, Alliance.BLUE);
 *   Turret turret = new Turret(aim);
 *   Flywheel flywheel = new Flywheel(aim);
 *   Intake intake = new Intake();
 *   RegisterBehavior(aim);          // ! 要第一個掛，砲台和飛輪才會用到這一圈的瞄準結果
 *   RegisterBehavior(turret);
 *   RegisterBehavior(flywheel);
 *   RegisterBehavior(intake);
 *
 *   // 之後在 Start()、Loop() 或自動的動作裡下命令；射球的等待條件照抄 Swerve_TeleOp 的 3-2
 *   turret.autoAim();
 *   flywheel.spinByDistance();
 *   intake.setMode(Intake.Mode.INTAKE);
 * </pre>
 *
 * 檔案分區：
 *   1. Alliance：聯盟
 *   2. IntakeConstants：進球
 *   3. FlywheelConstants：飛輪
 *   4. AimConstants：瞄準目標
 *   5. TurretConstants：砲台
 *   6. LimelightConstants：相機
 */
public final class SubsystemConstants {

    // =====================================================================
    // 1. Alliance：聯盟
    // =====================================================================

    public enum Alliance {
        BLUE, RED
    }

    // =====================================================================
    // 2. IntakeConstants：進球（各模式的功率在 Intake.Mode）
    // =====================================================================

    public static final class IntakeConstants {
        // TODO: 換機器要重新確認名稱與方向
        public static final String kRollerName = "intake 1";       // 吸球
        public static final String kFeederName = "intake 2";       // 把球送進飛輪
        public static final DcMotorSimple.Direction kRollerDirection = DcMotorSimple.Direction.FORWARD;
        // * 設成 REVERSE，吸球時兩顆馬達的功率才會都是正的
        public static final DcMotorSimple.Direction kFeederDirection = DcMotorSimple.Direction.FORWARD;
    }

    // =====================================================================
    // 3. FlywheelConstants：飛輪
    // =====================================================================

    public static final class FlywheelConstants {
        // TODO: 換機器要重新確認名稱、方向與編碼器格數
        public static final String kMotorName = "shooter";
        public static final DcMotorSimple.Direction kDirection = DcMotorSimple.Direction.REVERSE;
        public static final double kTicksPerRev = 28.0;             // 馬達編碼器一圈的格數

        // 3-1 馬達內建的轉速 PIDF（SDK 自己的單位：32767 = 全功率，誤差與目標用 格/s 計）
        // * 用調參網頁的「飛輪」那一章量：F 量出來、P 自動調；I、D 用不到
        // TODO: 換飛輪或馬達要重調
        public static final double kP = 130.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double kF = 12.88;

        // 3-2 轉速跟目標差這麼多以內，就算可以射球
        public static final double kReadyToleranceRpm = 100.0;      // 單位 RPM

        // 3-3 距離 → 轉速（中間用直線內插；兩個陣列的格數要一樣，距離要由小到大）
        // * 用調參網頁「飛輪」那一章的「距離與轉速」量：量 4 個距離就會算出曲線，再列出這兩行給你貼（網頁用 cm，已經換算成 in）
        // * 距離 = 砲台轉軸到目標中心的水平距離（跟 AimTarget 算的一樣）
        // ! 超出表格範圍時固定用頭尾的轉速，不會往外推算
        // ? 49 in 比前後兩點連線高約 110 RPM，是否為量測誤差？
        public static final double[] kDistanceInches = {36.0, 37.0, 39.0, 42.0, 44.0, 48.0, 49.0, 50.0, 51.0, 61.0};
        public static final double[] kRpm = {3375.0, 3375.0, 3375.0, 3380.0, 3380.0, 3390.0, 3530.0, 3470.0, 3480.0, 3670.0};

        // 3-4 還不知道目標距離時（目標座標沒填、Pinpoint 沒接）用的固定轉速 = 表格最近的那一格
        public static final double kNoTargetRpm = kRpm[0];          // 單位 RPM

        static PIDFCoefficients pidf() {
            return new PIDFCoefficients(kP, kI, kD, kF);
        }
    }

    // =====================================================================
    // 4. AimConstants：瞄準目標
    // =====================================================================

    public static final class AimConstants {
        // 4-1 藍方兩個 CELL 的開口正中央 {x, y}（單位 in，Pedro 座標：原點在場地左下角，範圍 0 ~ 144）
        // * 車子過了半場（x = 72）就換瞄準那一半的 CELL；紅方的兩點自動轉 180° 得到，不用另外填
        // TODO: 填入實際量到的座標。NaN = 還沒填，這時砲台不會轉、飛輪用固定的 kNoTargetRpm
        // * 照手冊圖 9-9 ~ 9-11 算出來是左 {55.5, 59}、右 {88.5, 59}，場地誤差約 ±1 in；模擬器用這組當起點，拖好可以直接寫進來
        // * 到了場地：手動時用手把 2 十字鍵移，畫面上的數字抄回這裡
        // ! 這是「舉起來」時的位置；場地圖畫的是開場，藍方左邊那個正壓在下面，看起來會偏外側
        // ! 座標原點要跟 TeleOpStartConstants、自動起點用同一個，不然會瞄錯地方
        public static final double[] kBlueLeftGoalInches = {Double.NaN, Double.NaN};    // x < 72 那一半
        public static final double[] kBlueRightGoalInches = {Double.NaN, Double.NaN};   // x > 72 那一半

        // 4-2 過半場超過這麼遠才換瞄準點，避免停在半場線上時來回跳（鎖死，不調）
        public static final double kFieldInches = 144.0;
        public static final double kHalfSwitchInches = 3.0;
        // 4-3 離目標這麼近時角度沒有意義，沿用上一次的（鎖死，不調）
        public static final double kMinAimDistanceInches = 1.0;

        // 4-4 瞄準線：開口左右寬 20 in，沿著場地 y 方向；扣掉球和誤差，正中央往兩邊各 5 in 以內才打得進（鎖死，不調）
        // * 單砲台永遠瞄正中央，從哪裡射都最不容易偏出去；雙砲台才沿著這條線左右分開
        public static final double kLineHalfInches = 5.0;
        // 4-5 雙砲台：兩條瞄準線在目標處隔多遠；越大越不會相撞，但越靠近開口邊緣、越容易射偏
        public static final double kPairGapInches = 4.5;
        public static final double kBallInches = 3.6;               // 最大的球（NECTAR）直徑：隔得比這個近就會相撞
        // 4-6 兩座幾乎前後排成一直線時，左右差超過這麼多才對調，避免來回跳（鎖死，不調）
        public static final double kPairSwitchInches = 0.25;
    }

    // =====================================================================
    // 5. TurretConstants：砲台（0° = 車頭正前方，逆時針為正）
    // =====================================================================

    public static final class TurretConstants {
        public enum Type {
            SERVO,   // 位置型伺服
            CR       // 連續旋轉伺服 + 類比絕對編碼器
        }

        // 5-1 共用
        // TODO: 換機器要重新確認
        public static final Type kType = Type.CR;
        public static final String kServoName = "turn";
        public static final double kDirection = -1.0;               // 伺服正方向：逆時針 +1，順時針 -1
        public static final double kOffsetXInches = -1.5;           // 砲台轉軸相對車子中心（前為正）
        public static final double kOffsetYInches = 0.0;            // 同上（左為正）
        public static final double kReadyToleranceDeg = 3.0;        // 單位 deg：差這麼多以內算瞄準了

        // 5-2 SERVO 型
        public static final double kGearRatio = 10.0 / 11.0;        // 砲台齒數 / 伺服齒數
        public static final double kServoRangeDeg = 350.0;          // 單位 deg：position 0 → 1 伺服轉多少
        public static final double kCenterPosition = 0.87;          // 砲台朝正前方時的 position
        public static final double kMinPosition = 0.0;
        public static final double kMaxPosition = 1.0;

        // 5-3 CR 型：編碼器
        // TODO: 量實際的最低、最高電壓；正前方與兩端用調參網頁的「砲台」那一章量
        public static final String kEncoderName = "turnEncoder";
        public static final double kAnalogMinVolts = 0.0;           // 單位 V：對應 0°
        public static final double kAnalogMaxVolts = 3.3;           // 單位 V：對應 360°
        public static final double kEncoderDirection = 1.0;         // 逆時針轉時角度變大 +1，變小 -1
        public static final double kEncoderOffsetDeg = 0.0;         // 單位 deg，範圍 0 ~ 360：朝正前方時的原始角度
        // 兩端最多能轉到哪裡（從正前方算）；兩個相差 360 = 沒有極限，會走最短方向、可以一直轉
        // ! 線不能一直往同一個方向轉的砲台，量好之前不要用自動瞄準
        public static final double kMinAngleDeg = -180.0;           // 單位 deg，範圍 -310 ~ -30（沒有極限時 -180）
        public static final double kMaxAngleDeg = 180.0;            // 單位 deg，範圍 30 ~ 310（沒有極限時 180）

        // 5-4 CR 型：控制（誤差以 rad 計）；用調參網頁的「砲台」那一章量
        public static final double kP = 1.146;                      // power / rad（= 0.020 power / deg）
        public static final double kD = 0.0;                        // power / (rad/s)
        public static final double kF = 0.0;                        // power，範圍 0 ~ 1：剛好推得動的功率
        // 車子移動、旋轉時讓砲台跟得上；0 = 不使用
        // TODO: 用調參網頁「砲台」那一章量出來再填
        public static final double kV = 0.0;                        // power / (rad/s)
        public static final double kDeadbandDeg = 1.5;              // 單位 deg：誤差小於此值就停
        public static final double kMaxPower = 1.0;                 // 範圍 0 ~ 1
    }

    // =====================================================================
    // 6. LimelightConstants：相機
    // =====================================================================

    public static final class LimelightConstants {
        public static final String kName = "limelight";
        public static final int kPollRateHz = 50;                   // 每秒抓幾次
        public static final int kBluePipeline = 0;
        public static final int kRedPipeline = 1;
        public static final long kMaxStalenessMs = 200;             // 單位 ms：影像比這個舊就不採用（鎖死，不調）
    }

    private SubsystemConstants() {
    }
}
