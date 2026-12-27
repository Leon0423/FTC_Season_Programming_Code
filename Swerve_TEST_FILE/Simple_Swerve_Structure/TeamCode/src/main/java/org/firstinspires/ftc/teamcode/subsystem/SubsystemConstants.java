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
 *   Turret turret = new Turret(aim, TurretConstants.kMain);   // 雙砲台：kLeft、kRight 各 new 一座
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
 *   5. TurretConstants：砲台（單砲台、雙砲台在 5-2 切換）
 *   6. TurretConfig：一座砲台的全部設定
 *   7. LimelightConstants：相機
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
        public static final DcMotorSimple.Direction kFeederDirection = DcMotorSimple.Direction.REVERSE;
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
        // 4-1 藍方的目標座標（單位 in）；紅方由程式繞場地中心轉 180° 換算，不用另外填
        // * 座標以模擬器（tools/DesktopSim）為準：原點在場地角落，x、y 都是 0 ~ 144
        // *   看 field.png 原圖：原點 = 右下角，+x 往上，+y 往左；滑鼠移到模擬器的場地上會顯示座標
        // ! 起點（TeleOpStartConstants、自動的起點）也要用同一個座標，不然會瞄錯地方
        // TODO: 填入實際目標座標。NaN = 還沒填，這時砲台不會轉、飛輪用固定的 kNoTargetRpm
        // ? 從 field.png 推估藍方兩個目標約在 (83, 59)、(56, 59)，誤差可能有幾吋；要瞄準哪一個？
        public static final double kBlueTargetXInches = Double.NaN;
        public static final double kBlueTargetYInches = Double.NaN;

        // 4-2 場地邊長（單位 in，鎖死，不調）
        public static final double kFieldInches = 144.0;

        /** 藍方的 x 或 y (in) → 這個聯盟的 x 或 y；場地繞中心轉 180° 對稱（不是左右對稱），所以 x、y 都要換 */
        public static double forAlliance(double blueInches, Alliance alliance) {
            return alliance == Alliance.RED ? kFieldInches - blueInches : blueInches;
        }

        // 4-3 離目標這麼近時角度沒有意義，沿用上一次的（鎖死，不調）
        public static final double kMinAimDistanceInches = 1.0;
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
        public static final Type kType = Type.SERVO;                // * 要換成連續旋轉伺服只改這一行
        public static final double kReadyToleranceDeg = 3.0;        // 單位 deg：差這麼多以內算瞄準了

        // 5-2 每一座砲台（欄位說明見 6. TurretConfig）
        // * 三個 position 用 OpMode「Test_4_TurretServo」量，結果會照這個格式列出來
        // ! NaN = 還沒量，這座砲台完全不會動；轉到底之前就要停，不要量到卡住的位置
        // TODO: 量左右兩端的 position 與角度、轉完全程的秒數；換機器要重新確認名稱與位置
        public static final TurretConfig kMain = new TurretConfig("砲台", "turn",
                -1.5, 0.0,
                new ServoRange(0.87, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN),
                new CrRange(TurretConstants.kEncoderName, TurretConstants.kDirection, TurretConstants.kEncoderDirection,
                        TurretConstants.kEncoderOffsetDeg, TurretConstants.kMinAngleDeg, TurretConstants.kMaxAngleDeg));
        // TODO: 雙砲台裝好後填位置與三個 position；CR 型另外要各自的編碼器，還沒有所以是 null
        public static final TurretConfig kLeft = new TurretConfig("左砲台", "turnLeft",
                Double.NaN, Double.NaN,
                new ServoRange(Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN), null);
        public static final TurretConfig kRight = new TurretConfig("右砲台", "turnRight",
                Double.NaN, Double.NaN,
                new ServoRange(Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN), null);

        // * 這台機器裝了哪幾座：雙砲台改成 {kLeft, kRight}，手動與測試程式都會跟著換
        public static final TurretConfig[] kTurrets = {kMain};

        // 5-3 CR 型：伺服方向與編碼器（單砲台 kMain 用；調參網頁會直接改這裡的數字）
        // TODO: 量實際的最低、最高電壓；正前方與兩端用調參網頁的「砲台」那一章量
        public static final String kEncoderName = "turnEncoder";
        public static final double kDirection = -1.0;               // 伺服正方向：逆時針 +1，順時針 -1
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
    // 6. TurretConfig：一座砲台的全部設定（數值填在 5-2）
    // =====================================================================

    public static final class TurretConfig {
        public final String name;               // 畫面上顯示的名字
        public final String servoName;          // 要跟 Robot Configuration 一致
        public final double offsetXInches;      // 砲台轉軸相對「機器中心」，單位 in：前為正
        public final double offsetYInches;      // 同上：左為正
        public final ServoRange servo;          // SERVO 型用
        public final CrRange cr;                // CR 型用；null = 還沒設定

        public TurretConfig(String name, String servoName, double offsetXInches, double offsetYInches,
                            ServoRange servo, CrRange cr) {
            this.name = name;
            this.servoName = servoName;
            this.offsetXInches = offsetXInches;
            this.offsetYInches = offsetYInches;
            this.servo = servo;
            this.cr = cr;
        }
    }

    /**
     * SERVO 型：正前方與左右兩端各量一次，中間用直線內插
     * * 伺服方向、齒輪比、行程都已經包含在這三個點裡，不用另外填
     */
    public static final class ServoRange {
        public final double frontPosition;      // 朝正前方 (0°) 時的 position，範圍 0 ~ 1
        public final double leftPosition;       // 最左端的 position
        public final double leftDeg;            // 最左端的角度，單位 deg，從正前方往左算，一定是正的
        public final double rightPosition;      // 最右端的 position
        public final double rightDeg;           // 最右端的角度，單位 deg，從正前方往右算，一定是負的
        public final double sweepSec;           // 從一端轉到另一端要幾秒：伺服不會回報角度，用這個推算轉到哪了

        public ServoRange(double frontPosition, double leftPosition, double leftDeg,
                          double rightPosition, double rightDeg, double sweepSec) {
            this.frontPosition = frontPosition;
            this.leftPosition = leftPosition;
            this.leftDeg = leftDeg;
            this.rightPosition = rightPosition;
            this.rightDeg = rightDeg;
            this.sweepSec = sweepSec;
        }

        /** 這組數字不能用的原因；空字串 = 可以用 */
        public String problem() {
            // * NaN 的任何比較都是 false，所以條件都寫成「不符合正確範圍」
            if (Double.isNaN(frontPosition + leftPosition + leftDeg + rightPosition + rightDeg + sweepSec)) {
                return "正前方、左右兩端或秒數還沒量";
            }
            if (!(leftDeg > 0.0 && rightDeg < 0.0)) return "左端角度要是正的，右端要是負的";
            if (Math.min(leftPosition, rightPosition) < 0.0 || Math.max(leftPosition, rightPosition) > 1.0) {
                return "position 要在 0 ~ 1";
            }
            if ((leftPosition - frontPosition) * (frontPosition - rightPosition) <= 0.0) {
                return "正前方的 position 要在左右兩端的中間";
            }
            return sweepSec > 0.0 ? "" : "秒數要大於 0";
        }
    }

    /** CR 型：編碼器與兩端極限（意思見 5-3） */
    public static final class CrRange {
        public final String encoderName;
        public final double direction;          // 伺服正方向：逆時針 +1，順時針 -1
        public final double encoderDirection;   // 逆時針轉時角度變大 +1，變小 -1
        public final double offsetDeg;          // 單位 deg，範圍 0 ~ 360
        public final double minDeg;             // 單位 deg
        public final double maxDeg;             // 單位 deg

        public CrRange(String encoderName, double direction, double encoderDirection,
                       double offsetDeg, double minDeg, double maxDeg) {
            this.encoderName = encoderName;
            this.direction = direction;
            this.encoderDirection = encoderDirection;
            this.offsetDeg = offsetDeg;
            this.minDeg = minDeg;
            this.maxDeg = maxDeg;
        }
    }

    // =====================================================================
    // 7. LimelightConstants：相機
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
