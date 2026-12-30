package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * 機構常數：進球、飛輪、砲台、瞄準、Limelight 的設定
 * ! 機構要 RegisterBehavior 才會跑，而且 AimTarget 要第一個掛，砲台和飛輪才會用到同一圈的瞄準結果
 */
public final class SubsystemConstants {

    // =====================================================================
    // 1. Alliance：聯盟
    // =====================================================================

    public enum Alliance {
        BLUE, RED
    }

    // =====================================================================
    // 2. IntakeConstants：進球
    // =====================================================================

    public static final class IntakeConstants {
        // TODO: 換機器要重新確認名稱與方向
        public static final String kRollerName = "intake 1";       // 吸球
        public static final String kFeederName = "intake 2";       // 把球送進飛輪
        public static final DcMotorSimple.Direction kRollerDirection = DcMotorSimple.Direction.REVERSE;
        public static final DcMotorSimple.Direction kFeederDirection = DcMotorSimple.Direction.FORWARD;

        // 2-1 功率（範圍 0 ~ 1，方向在 Intake.Mode）
        public static final double kIdleRollerPower = 0.4;        // 沒按鍵時慢轉，讓球不會掉出來
        public static final double kIntakeRollerPower = 1.0;      // 吸球
        public static final double kShootFeederPower = 1.0;       // 射球時送球輪；越小，每顆球隔越久
    }

    // =====================================================================
    // 3. FlywheelConstants：飛輪
    // =====================================================================

    public static final class FlywheelConstants {
        // TODO: 換機器要重新確認名稱、方向與編碼器格數
        public static final String kMotorName = "shooter";
        public static final DcMotorSimple.Direction kDirection = DcMotorSimple.Direction.REVERSE;
        // TODO: 雙砲台第二座的名稱與方向是暫定的，接好後確認
        public static final String kSecondMotorName = "shooter2";
        public static final DcMotorSimple.Direction kSecondDirection = DcMotorSimple.Direction.REVERSE;
        public static final double kTicksPerRev = 28.0;             // 馬達編碼器一圈的格數

        // 3-1 馬達內建的轉速 PIDF（SDK 自己的單位：32767 = 全功率，誤差與目標用 格/s 計）
        // TODO: 換飛輪或馬達要重調
        public static final double kP = 130.0;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double kF = 12.88;

        // 3-2 轉速跟目標差這麼多以內，就算可以射球
        public static final double kReadyToleranceRpm = 100.0;

        // 3-3 距離 → 轉速（兩個陣列格數要一樣，距離由小到大；用「實測」量）
        // 最少填最近、最遠兩格，中間照拋物線補；中間不準就在那裡多量一格
        // ! 超出表格範圍時固定用頭尾的轉速，不會往外推算
        public static final double[] kDistanceInches = {22.4, 48.8, 72.6};
        public static final double[] kRpm = {2800, 3400, 4000};
        // 單砲台、雙砲台 A、雙砲台 B 各一份，互不影響（上面那兩行是單砲台的）
        // TODO: 雙砲台 A、B 自己的表，雙砲台模式用「實測」選哪一座量
        public static final double[] kPairADistanceInches = {22.4, 48.8, 72.6};
        public static final double[] kPairARpm = {2800, 3400, 4000};
        public static final double[] kSecondDistanceInches = {22.4, 48.8, 72.6};
        public static final double[] kSecondRpm = {2800, 3400, 4000};

        // 角度修正：查完距離表再加多少 RPM。角度 = 從開口看車子在哪（正前方 0、往左為正），兩格中間直線補
        // TODO: 實車量：同一距離換角度射，跟正前方差多少就填多少；換籃框或射手要重量
        public static final double[] kAngleDeg = {-60.0, -30.0, 0.0, 30.0, 60.0};   // 單位 deg，由小到大
        public static final double[] kAngleRpm = {0.0, 0.0, 0.0, 0.0, 0.0};         // 單砲台；範圍 -500 ~ 500
        public static final double[] kPairAAngleRpm = {0.0, 0.0, 0.0, 0.0, 0.0};    // 雙砲台 A；範圍 -500 ~ 500
        public static final double[] kSecondAngleRpm = {0.0, 0.0, 0.0, 0.0, 0.0};   // 雙砲台 B；範圍 -500 ~ 500

        // 全部都射太短 → 加；太遠 → 減；只有某個距離不準才改上面的表
        public static final double kRpmOffset = 0.0;                // 範圍 -500 ~ 500

        // 3-4 還不知道目標距離時用的固定轉速 = 表格最近的那一格
        public static final double kNoTargetRpm = kRpm[0];

        static PIDFCoefficients pidf() {
            return new PIDFCoefficients(kP, kI, kD, kF);
        }
    }

    // =====================================================================
    // 4. AimConstants：瞄準目標
    // =====================================================================

    public static final class AimConstants {
        // 4-1 四個籃框：只有開口正中央的位置不一樣（單位 in，Pedro 座標：原點在場地左下角，範圍 0 ~ 144）
        // ! 這是「舉起來」時的位置；場地圖畫的是開場，藍方左邊那個正壓在下面，看起來會偏外側
        // ! 座標原點要跟 TeleOpStartConstants、自動起點用同一個，不然會瞄錯地方
        public static final double[] kBlueLeftGoalInches = {55.5, 59.0};    // x < 72 那一半
        public static final double[] kBlueRightGoalInches = {88.5, 59.0};   // x > 72 那一半

        // 4-2 過半場超過這麼遠才換瞄準點，避免停在半場線上時來回跳（鎖死，不調）
        public static final double kFieldInches = 144.0;
        public static final double kHalfSwitchInches = 3.0;
        // 4-3 離目標這麼近時角度沒有意義，沿用上一次的（鎖死，不調）
        public static final double kMinAimDistanceInches = 1.0;
        // 邊跑邊射的補償：往車子移動方向偏 = 調大；往反方向偏 = 調小；0 = 不補償
        // TODO: 用手機慢動作量球從出口到進框的時間
        // * 只填這一個距離的，其他距離照「距離 ÷ 轉速」換算（固定仰角時飛行時間就跟它成正比）：近的短、遠的長
        public static final double kBallFlightSec = 0.6;            // 估計值，範圍 0 ~ 1.5
        public static final double kBallFlightInches = 48.8;        // 上面那個時間是離多遠時量的
        // ! 補償量不可以濾波：球帶走的是出手那一刻的車速，慢慢跟會讓全速來回時的落點從偏 16 cm 變成 60 cm（模擬）

        // 4-4 開口中心線的一半長，畫場地圖用（鎖死，不調）
        public static final double kLineHalfInches = 5.0;
        // 開口的五個角，俯視、相對開口正中央 {往場地中央, 左右}（鎖死，不調）
        public static final double[][] kOpeningInches = {{-2.8, -10.0}, {1.0, -10.0}, {4.2, 0.0}, {1.0, 10.0}, {-2.8, 10.0}};
        public static final double kBallInches = 3.6;               // 最大的球（NECTAR）直徑
        // 4-5 雙砲台瞄哪裡：true = 雙點（截面積中心左右各一點），false = 單點（都瞄截面積中心）
        // ! 兩座共用一顆送球輪，球會一起出去：單點時兩顆球可能在籃框前相撞
        public static final boolean kPairTwoPoints = true;
        public static final double kPairGapInches = 5.4;            // 單位 in，範圍 0 ~ 10（5.4 = 1.5 顆大球）：雙點時兩點隔多遠（離中心各一半）；越大越靠近開口邊緣
    }

    // =====================================================================
    // 5. TurretConfig：一座砲台自己的設定（幾座就幾份）
    // =====================================================================

    /** 一座砲台自己的設定 */
    public static final class TurretConfig {
        public final TurretConstants.Type type;
        public final String servoName, encoderName;              // SERVO 型沒有編碼器，是 null
        public final double offsetXInches, offsetYInches;        // 轉軸相對車子中心（前為正、左為正）
        public final double direction;                           // 伺服正方向：逆時針 +1，順時針 -1
        public final double centerPosition;                      // SERVO 型：朝正前方時的 position
        public final double encoderDirection, encoderOffsetDeg;  // CR 型：編碼器的方向、朝正前方時的原始角度
        public final double minAngleDeg, maxAngleDeg;            // CR 型：兩端最多能轉到哪裡

        /** SERVO 型（位置型伺服） */
        public TurretConfig(String servoName, double offsetXInches, double offsetYInches, double direction, double centerPosition) {
            this(TurretConstants.Type.SERVO, servoName, null, offsetXInches, offsetYInches, direction, centerPosition, 1.0, 0.0, -180.0, 180.0);
        }

        /** CR 型 */
        public TurretConfig(String servoName, String encoderName, double offsetXInches, double offsetYInches, double direction,
                            double encoderDirection, double encoderOffsetDeg, double minAngleDeg, double maxAngleDeg) {
            this(TurretConstants.Type.CR, servoName, encoderName, offsetXInches, offsetYInches, direction, Double.NaN,
                    encoderDirection, encoderOffsetDeg, minAngleDeg, maxAngleDeg);
        }

        private TurretConfig(TurretConstants.Type type, String servoName, String encoderName, double offsetXInches, double offsetYInches,
                             double direction, double centerPosition, double encoderDirection, double encoderOffsetDeg,
                             double minAngleDeg, double maxAngleDeg) {
            this.type = type;
            this.servoName = servoName;
            this.encoderName = encoderName;
            this.offsetXInches = offsetXInches;
            this.offsetYInches = offsetYInches;
            this.direction = direction;
            this.centerPosition = centerPosition;
            this.encoderDirection = encoderDirection;
            this.encoderOffsetDeg = encoderOffsetDeg;
            this.minAngleDeg = minAngleDeg;
            this.maxAngleDeg = maxAngleDeg;
        }
    }

    // =====================================================================
    // 6. TurretConstants：砲台（0° = 車頭正前方，逆時針為正）
    // =====================================================================

    public static final class TurretConstants {
        public enum Type {
            SERVO,   // 位置型伺服
            CR       // 連續旋轉伺服 + 類比絕對編碼器
        }

        // 6-1 共用
        // TODO: 換機器要重新確認
        public static final Type kType = Type.SERVO;
        public static final String kServoName = "turn";
        public static final double kDirection = 1.0;               // 伺服正方向：逆時針 +1，順時針 -1
        public static final double kOffsetXInches = -1.5;           // 砲台轉軸相對車子中心（前為正）
        public static final double kOffsetYInches = 0.0;            // 同上（左為正）
        // TODO: 實車試射後填；每個方向都往同一邊偏同樣多才調這個
        public static final double kAngleTrimDeg = 0.0;             // 單位 deg，範圍 -15 ~ 15：球偏右 → 加；偏左 → 減
        public static final double kReadyToleranceDeg = 3.0;        // 差這麼多以內算瞄準了，要比 kDeadbandDeg 大

        // 6-2 SERVO 型
        public static final double kGearRatio = 10.0 / 11.0;        // 砲台齒數 / 伺服齒數
        // TODO: 換伺服要重量：正前方準、轉越多偏越多才調這個
        public static final double kServoRangeDeg = 350.0;          // 單位 deg，範圍 280 ~ 400，position 0 → 1 伺服轉多少：砲台轉不夠 → 減；轉過頭 → 加
        // TODO: 用手機慢動作量砲台轉 180° 花多久
        public static final double kServoSpeedDegPerSec = 300.0;    // 估計值，範圍 100 ~ 600：還沒轉到就射 → 減
        // TODO: 換機器要重量：即時調整「砲台」選「量伺服」，量法見 README 第 5 節
        public static final double kCenterPosition = 0.27;          // 砲台朝正前方時的 position
        // ! 0 ~ 1 = 還沒量，程式會讓伺服轉到底，可能扯到線或撞到
        public static final double kMinPosition = 0.0;              // 範圍 0 ~ 1：線還沒拉緊的最小 position
        public static final double kMaxPosition = 1.0;              // 範圍 0 ~ 1：線還沒拉緊的最大 position

        // TODO: 實車確認；邊跑時砲台落後就調大，超前就調小
        public static final double kServoLeadSec = 0.08;            // 估計值

        // 6-3 CR 型：編碼器
        // TODO: 量實際的最低、最高電壓；正前方與兩端用調參網頁的「砲台」那一章量
        public static final String kEncoderName = "turnEncoder";
        public static final double kAnalogMinVolts = 0.0;           // 對應 0°
        public static final double kAnalogMaxVolts = 3.3;           // 對應 360°
        public static final double kEncoderDirection = 1.0;         // 逆時針轉時角度變大 +1，變小 -1
        public static final double kEncoderOffsetDeg = 0.0;         // 單位 deg，範圍 0 ~ 360：朝正前方時的原始角度
        // ! 編碼器在伺服裡 = kGearRatio；直接裝在砲台上 = 1.0。填錯會轉越多偏越多
        public static final double kEncoderGearRatio = kGearRatio;  // 砲台轉一圈，編碼器轉幾圈
        // ! 兩端 = 線還沒拉緊的地方，到了就會往回轉。還沒量（-180、180）時，只在「開機位置」左右各 170° 內轉
        // ! 編碼器不知道線已經繞了幾圈：每次按 INIT 前，砲台要在正前方附近、線是鬆的
        public static final double kMinAngleDeg = -180.0;           // 單位 deg，範圍 -310 ~ -30（還沒量 = -180）
        public static final double kMaxAngleDeg = 180.0;            // 單位 deg，範圍 30 ~ 310（還沒量 = 180）

        // 6-4 CR 型：控制（誤差以 rad 計）
        public static final double kP = 1.146;                      // power / rad（= 0.020 power / deg）
        public static final double kD = 0.0;                        // power / (rad/s)
        public static final double kF = 0.0;                        // power，範圍 0 ~ 1：剛好推得動的功率
        // TODO: 用調參網頁「砲台」那一章量出來再填
        public static final double kV = 0.0;                        // power / (rad/s)
        public static final double kMaxPower = 1.0;                 // 範圍 0.1 ~ 1：衝過頭會拉到線就調小
        public static final double kDeadbandDeg = 1.5;              // 單位 deg，範圍 0.5 ~ 2.5：停著會抖就調大，停不準就調小

        // 6-5 單砲台車
        public static final TurretConfig kMain = kType == Type.SERVO
                ? new TurretConfig(kServoName, kOffsetXInches, kOffsetYInches, kDirection, kCenterPosition)
                : new TurretConfig(kServoName, kEncoderName, kOffsetXInches, kOffsetYInches, kDirection,
                        kEncoderDirection, kEncoderOffsetDeg, kMinAngleDeg, kMaxAngleDeg);

        // 6-6 雙砲台車：A 在前、B 在後，種類跟 kType 一樣；兩端、全程、提前量、增益兩座共用
        // TODO: B 的伺服名稱、方向、正前方，和兩座的前後位置都是暫定的，要實車量
        // TODO: 實車試射後填；A、B 各修各的，單砲台用 6-1 的 kAngleTrimDeg
        public static final double kPairAAngleTrimDeg = 0.0;         // 單位 deg，範圍 -15 ~ 15：A 的球偏右 → 加；偏左 → 減
        public static final double kSecondAngleTrimDeg = 0.0;       // 單位 deg，範圍 -15 ~ 15：B 的球偏右 → 加；偏左 → 減
        public static final double kSecondCenterPosition = 0.27;    // B 朝正前方時的 position，範圍 0 ~ 1
        public static final String kSecondServoName = "turn2";
        public static final double kSecondDirection = 1.0;          // B 的伺服正方向：逆時針 +1，順時針 -1
        // TODO: B 改用 CR 型時，編碼器的名稱、方向、零點要實車量
        public static final String kSecondEncoderName = "turnEncoder2";
        public static final double kSecondEncoderDirection = 1.0;
        public static final double kSecondEncoderOffsetDeg = 0.0;   // 單位 deg，範圍 0 ~ 360：B 朝正前方時的原始角度
        public static final TurretConfig kPairA = kType == Type.SERVO
                ? new TurretConfig(kServoName, 3.5, 0.0, kDirection, kCenterPosition)
                : new TurretConfig(kServoName, kEncoderName, 3.5, 0.0, kDirection,
                        kEncoderDirection, kEncoderOffsetDeg, kMinAngleDeg, kMaxAngleDeg);
        public static final TurretConfig kPairB = kType == Type.SERVO
                ? new TurretConfig(kSecondServoName, -3.5, 0.0, kSecondDirection, kSecondCenterPosition)
                : new TurretConfig(kSecondServoName, kSecondEncoderName, -3.5, 0.0, kSecondDirection,
                        kSecondEncoderDirection, kSecondEncoderOffsetDeg, kMinAngleDeg, kMaxAngleDeg);
    }

    // =====================================================================
    // 7. LimelightConstants：相機
    // =====================================================================

    public static final class LimelightConstants {
        public static final String kName = "limelight";
        public static final int kPollRateHz = 50;                   // 每秒抓幾次
        public static final int kBluePipeline = 0;
        public static final int kRedPipeline = 1;
        public static final long kMaxStalenessMs = 200;             // 影像比這個舊就不採用
    }

    private SubsystemConstants() {
    }
}
