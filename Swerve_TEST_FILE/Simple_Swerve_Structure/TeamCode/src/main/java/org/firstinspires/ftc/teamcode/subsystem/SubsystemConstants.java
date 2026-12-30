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
        // ! 超出表格範圍時固定用頭尾的轉速，不會往外推算
        // ? 49 in 比前後兩點連線高約 110 RPM，是否為量測誤差？
        public static final double[] kDistanceInches = {37.1, 42.3, 47.6, 52.8, 58.1, 63.4, 68.6, 73.9, 79.1};
        public static final double[] kRpm = {3724, 3771, 3818, 3865, 3912, 3960, 4007, 4054, 4101};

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

        // 4-1-1 瞄準點離開口正中央多遠 {往場地中央（裡面）, 往左（站在車子那邊面對開口）}（單位 in）
        // TODO: 換發射機構要重新實測
        public static final double[] kAimOffsetInches = {0.075, -0.371};

        // 4-1-2 瞄準點沿著籃框裡的一條直線或弧線移（只有瞄點 POINT 用）
        // ! 由「實測」算出來再寫進來，不要自己填；後面四個都是 0 = 永遠瞄同一點
        // {看什麼移（0 = 方向 deg、1 = 距離 in）, 中間值, 一半範圍, 往裡一次, 往裡二次, 往左一次, 往左二次}
        public static final double[] kAimPath = {0, 0, 1, 0, 0, 0, 0};

        // 4-2 過半場超過這麼遠才換瞄準點，避免停在半場線上時來回跳（鎖死，不調）
        public static final double kFieldInches = 144.0;
        public static final double kHalfSwitchInches = 3.0;
        // 4-3 離目標這麼近時角度沒有意義，沿用上一次的（鎖死，不調）
        public static final double kMinAimDistanceInches = 1.0;
        // 邊跑邊射的補償：往車子移動方向偏 = 調大；往反方向偏 = 調小；0 = 不補償
        // TODO: 用手機慢動作量球從出口到進框的時間
        public static final double kBallFlightSec = 0.6;            // 估計值
        // ! 補償量不可以濾波：球帶走的是出手那一刻的車速，慢慢跟會讓全速來回時的落點從偏 16 cm 變成 60 cm（模擬）

        // 4-4 瞄準線：正中央往兩邊各這麼多（鎖死，不調）
        public static final double kLineHalfInches = 5.0;
        public enum AimMode {
            POINT,   // 瞄點：永遠瞄正中央
            LINE,    // 瞄線：正前方瞄正中央，越往旁邊開越往線的遠端移
            CHORD,   // 最長線：從車子往開口掃，球經過開口最長的那條線，瞄它的正中間
            PROJECTION   // 正射影：正面瞄底邊正中間，在旁邊就瞄遠側的三分之一；太斜時瞄回正中間
        }

        public static final AimMode kAimMode = AimMode.PROJECTION;
        // 正射影：車子超出籃框寬度後，再開這麼遠就完全移到三分之一（鎖死，不調）；慢慢移，砲台才不會來回跳
        static final double kThirdSlideInches = 5.0;
        // 車子離開口正前方這麼遠就移到線的端點（鎖死，不調）
        public static final double kLineFullInches = 48.0;
        // 開口的五個角，俯視、相對開口正中央 {往場地中央, 左右}（鎖死，不調）
        static final double[][] kOpeningInches = {{-2.8, -10.0}, {1.0, -10.0}, {4.2, 0.0}, {1.0, 10.0}, {-2.8, 10.0}};
        // 4-5 雙砲台：兩條瞄準線在目標處隔多遠；越大越不會相撞，但越容易射偏
        public static final double kPairGapInches = 4.5;
        public static final double kBallInches = 3.6;               // 最大的球（NECTAR）直徑：隔得比這個近就會相撞
        // 4-6 兩座幾乎前後排成一直線時，左右差超過這麼多才對調，避免來回跳（鎖死，不調）
        public static final double kPairSwitchInches = 0.25;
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
        public static final double kReadyToleranceDeg = 3.0;        // 差這麼多以內算瞄準了，要比 kDeadbandDeg 大

        // 6-2 SERVO 型
        public static final double kGearRatio = 10.0 / 11.0;        // 砲台齒數 / 伺服齒數
        public static final double kServoRangeDeg = 350.0;          // position 0 → 1 伺服轉多少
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

        // 6-5 車上有哪幾座砲台：一座一行；第二座例如 kSecond = new TurretConfig("turn2", 3.5, 0.0, -1.0, 0.5)
        public static final TurretConfig kMain = kType == Type.SERVO
                ? new TurretConfig(kServoName, kOffsetXInches, kOffsetYInches, kDirection, kCenterPosition)
                : new TurretConfig(kServoName, kEncoderName, kOffsetXInches, kOffsetYInches, kDirection,
                        kEncoderDirection, kEncoderOffsetDeg, kMinAngleDeg, kMaxAngleDeg);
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
