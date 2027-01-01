package org.firstinspires.ftc.teamcode.subsystem;

import org.firstinspires.ftc.teamcode.robot.config.RobotConfig;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * 機構常數：進球、飛輪、砲台、瞄準、Limelight、自動射球的設定
 * ! 各車不同的數字在 robot/<車名>_Constants.java（寫著 RobotConfig.current 的那些）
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
        public static final String kRollerName = RobotConfig.current.intake.kRollerName;
        public static final String kFeederName = RobotConfig.current.intake.kFeederName;
        public static final DcMotorSimple.Direction kRollerDirection = RobotConfig.current.intake.kRollerDirection;
        public static final DcMotorSimple.Direction kFeederDirection = RobotConfig.current.intake.kFeederDirection;

        // 2-1 功率（範圍 0 ~ 1，方向在 Intake.Mode）
        public static final double kIdleRollerPower = RobotConfig.current.intake.kIdleRollerPower;
        public static final double kIntakeRollerPower = RobotConfig.current.intake.kIntakeRollerPower;
        public static final double kShootFeederPower = RobotConfig.current.intake.kShootFeederPower;

        // 2-2 鏟花（位置型伺服）
        public static final String kRakeName = RobotConfig.current.intake.kRakeName;
        public static final boolean kInstalled = RobotConfig.current.intake.kInstalled;
        public static final double kRakeUpPosition = RobotConfig.current.intake.kRakeUpPosition;
        public static final double kRakeDownPosition = RobotConfig.current.intake.kRakeDownPosition;
    }

    // =====================================================================
    // 3. FlywheelConstants：飛輪
    // =====================================================================

    public static final class FlywheelConstants {
        public static final boolean kInstalled = RobotConfig.current.flywheel.kInstalled;
        public static final String kMotorName = RobotConfig.current.flywheel.kMotorName;
        public static final DcMotorSimple.Direction kDirection = RobotConfig.current.flywheel.kDirection;
        public static final String kSecondMotorName = RobotConfig.current.flywheel.kSecondMotorName;
        public static final DcMotorSimple.Direction kSecondDirection = RobotConfig.current.flywheel.kSecondDirection;
        public static final double kTicksPerRev = RobotConfig.current.flywheel.kTicksPerRev;

        // 3-1 馬達內建的轉速 PIDF（SDK 自己的單位：32767 = 全功率，誤差與目標用 格/s 計）
        public static final double kP = RobotConfig.current.flywheel.kP;
        public static final double kI = RobotConfig.current.flywheel.kI;
        public static final double kD = RobotConfig.current.flywheel.kD;
        public static final double kF = RobotConfig.current.flywheel.kF;

        // 3-2 轉速跟目標差這麼多以內，就算可以射球
        public static final double kReadyToleranceRpm = RobotConfig.current.flywheel.kReadyToleranceRpm;

        // 3-3 距離 → 轉速（兩個陣列格數要一樣，距離由小到大；用「實測」量）
        public static final double[] kDistanceInches = RobotConfig.current.flywheel.kDistanceInches;
        public static final double[] kRpm = RobotConfig.current.flywheel.kRpm;
        public static final double[] kPairADistanceInches = RobotConfig.current.flywheel.kPairADistanceInches;
        public static final double[] kPairARpm = RobotConfig.current.flywheel.kPairARpm;
        public static final double[] kSecondDistanceInches = RobotConfig.current.flywheel.kSecondDistanceInches;
        public static final double[] kSecondRpm = RobotConfig.current.flywheel.kSecondRpm;

        public static final double[] kAngleDeg = RobotConfig.current.flywheel.kAngleDeg;
        public static final double[] kAngleRpm = RobotConfig.current.flywheel.kAngleRpm;
        public static final double[] kPairAAngleRpm = RobotConfig.current.flywheel.kPairAAngleRpm;
        public static final double[] kSecondAngleRpm = RobotConfig.current.flywheel.kSecondAngleRpm;

        public static final double kRpmOffset = RobotConfig.current.flywheel.kRpmOffset;

        // 3-4 還不知道目標距離時用的固定轉速 = 表格最近的那一格
        public static final double kNoTargetRpm = kRpm[0];

        // 3-5 用掉速數射了幾顆
        public static final double kShotDropRpm = RobotConfig.current.flywheel.kShotDropRpm;
        public static final double kShotRecoverRpm = RobotConfig.current.flywheel.kShotRecoverRpm;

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
        public static final double kBallFlightSec = RobotConfig.current.aim.kBallFlightSec;
        public static final double kBallFlightInches = RobotConfig.current.aim.kBallFlightInches;
        // ! 補償量不可以濾波：球帶走的是出手那一刻的車速，慢慢跟會讓全速來回時的落點從偏 16 cm 變成 60 cm（模擬）

        // 4-4 開口中心線的一半長，畫場地圖用（鎖死，不調）
        public static final double kLineHalfInches = 5.0;
        // 開口的五個角，俯視、相對開口正中央 {往場地中央, 左右}（鎖死，不調）
        public static final double[][] kOpeningInches = {{-2.8, -10.0}, {1.0, -10.0}, {4.2, 0.0}, {1.0, 10.0}, {-2.8, 10.0}};
        public static final double kBallInches = 3.6;               // 最大的球（NECTAR）直徑
        // 4-5 雙砲台瞄哪裡：true = 雙點（截面積中心左右各一點），false = 單點（都瞄截面積中心）
        public static final boolean kPairTwoPoints = RobotConfig.current.aim.kPairTwoPoints;
        public static final double kPairGapInches = RobotConfig.current.aim.kPairGapInches;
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
        public static final int kCount = RobotConfig.current.turret.kCount;          // 0、1、2
        public static final Type kType = RobotConfig.current.turret.kType;
        public static final String kServoName = RobotConfig.current.turret.kServoName;
        public static final double kDirection = RobotConfig.current.turret.kDirection;
        public static final double kOffsetXInches = RobotConfig.current.turret.kOffsetXInches;
        public static final double kOffsetYInches = RobotConfig.current.turret.kOffsetYInches;
        public static final double kAngleTrimDeg = RobotConfig.current.turret.kAngleTrimDeg;
        public static final double kReadyToleranceDeg = RobotConfig.current.turret.kReadyToleranceDeg;

        // 6-2 SERVO 型
        public static final double kGearRatio = RobotConfig.current.turret.kGearRatio;
        public static final double kServoRangeDeg = RobotConfig.current.turret.kServoRangeDeg;
        public static final double kServoSpeedDegPerSec = RobotConfig.current.turret.kServoSpeedDegPerSec;
        public static final double kCenterPosition = RobotConfig.current.turret.kCenterPosition;
        public static final double kMinPosition = RobotConfig.current.turret.kMinPosition;
        public static final double kMaxPosition = RobotConfig.current.turret.kMaxPosition;

        public static final double kServoLeadSec = RobotConfig.current.turret.kServoLeadSec;

        // 6-3 CR 型：編碼器
        public static final String kEncoderName = RobotConfig.current.turret.kEncoderName;
        public static final double kAnalogMinVolts = RobotConfig.current.turret.kAnalogMinVolts;
        public static final double kAnalogMaxVolts = RobotConfig.current.turret.kAnalogMaxVolts;
        public static final double kEncoderDirection = RobotConfig.current.turret.kEncoderDirection;
        public static final double kEncoderOffsetDeg = RobotConfig.current.turret.kEncoderOffsetDeg;
        public static final double kEncoderGearRatio = RobotConfig.current.turret.kEncoderGearRatio;
        public static final double kMinAngleDeg = RobotConfig.current.turret.kMinAngleDeg;
        public static final double kMaxAngleDeg = RobotConfig.current.turret.kMaxAngleDeg;

        // 6-4 CR 型：控制（誤差以 rad 計）
        public static final double kP = RobotConfig.current.turret.kP;
        public static final double kD = RobotConfig.current.turret.kD;
        public static final double kF = RobotConfig.current.turret.kF;
        public static final double kV = RobotConfig.current.turret.kV;
        public static final double kMaxPower = RobotConfig.current.turret.kMaxPower;
        public static final double kDeadbandDeg = RobotConfig.current.turret.kDeadbandDeg;

        // 6-5 單砲台車
        public static final TurretConfig kMain = kType == Type.SERVO
                ? new TurretConfig(kServoName, kOffsetXInches, kOffsetYInches, kDirection, kCenterPosition)
                : new TurretConfig(kServoName, kEncoderName, kOffsetXInches, kOffsetYInches, kDirection,
                        kEncoderDirection, kEncoderOffsetDeg, kMinAngleDeg, kMaxAngleDeg);

        // 6-6 雙砲台車：A 在前、B 在後，種類跟 kType 一樣；兩端、全程、提前量、增益兩座共用
        public static final double kPairAAngleTrimDeg = RobotConfig.current.turret.kPairAAngleTrimDeg;
        public static final double kSecondAngleTrimDeg = RobotConfig.current.turret.kSecondAngleTrimDeg;
        public static final double kSecondCenterPosition = RobotConfig.current.turret.kSecondCenterPosition;
        public static final String kSecondServoName = RobotConfig.current.turret.kSecondServoName;
        public static final double kSecondDirection = RobotConfig.current.turret.kSecondDirection;
        public static final String kSecondEncoderName = RobotConfig.current.turret.kSecondEncoderName;
        public static final double kSecondEncoderDirection = RobotConfig.current.turret.kSecondEncoderDirection;
        public static final double kSecondEncoderOffsetDeg = RobotConfig.current.turret.kSecondEncoderOffsetDeg;
        public static final TurretConfig kPairA = kType == Type.SERVO
                ? new TurretConfig(kServoName, RobotConfig.current.turret.kPairAOffsetXInches, 0.0, kDirection, kCenterPosition)
                : new TurretConfig(kServoName, kEncoderName, RobotConfig.current.turret.kPairAOffsetXInches, 0.0, kDirection,
                        kEncoderDirection, kEncoderOffsetDeg, kMinAngleDeg, kMaxAngleDeg);
        public static final TurretConfig kPairB = kType == Type.SERVO
                ? new TurretConfig(kSecondServoName, RobotConfig.current.turret.kSecondOffsetXInches, 0.0, kSecondDirection, kSecondCenterPosition)
                : new TurretConfig(kSecondServoName, kSecondEncoderName, RobotConfig.current.turret.kSecondOffsetXInches, 0.0, kSecondDirection,
                        kSecondEncoderDirection, kSecondEncoderOffsetDeg, kMinAngleDeg, kMaxAngleDeg);
    }

    // =====================================================================
    // 7. LimelightConstants：相機
    // =====================================================================

    public static final class LimelightConstants {
        public static final String kName = RobotConfig.current.limelight.kName;
        public static final int kPollRateHz = 50;                   // 每秒抓幾次
        public static final int kBluePipeline = RobotConfig.current.limelight.kBluePipeline;
        public static final int kRedPipeline = RobotConfig.current.limelight.kRedPipeline;
        public static final long kMaxStalenessMs = 200;             // 影像比這個舊就不採用
    }

    // =====================================================================
    // 8. AutoShotConstants：自動的射球與吸球（單位 s）
    // =====================================================================

    public static final class AutoShotConstants {
        public static final int kBallsPerShot = RobotConfig.current.autoshot.kBallsPerShot;
        public static final double kReadyTimeoutSec = RobotConfig.current.autoshot.kReadyTimeoutSec;
        public static final double kFeedTimeoutSec = RobotConfig.current.autoshot.kFeedTimeoutSec;
        public static final double kCollectWaitSec = RobotConfig.current.autoshot.kCollectWaitSec;
        public static final double kIntakeOffDelaySec = RobotConfig.current.autoshot.kIntakeOffDelaySec;
        public static final double kIntakeLeadSec = RobotConfig.current.autoshot.kIntakeLeadSec;
    }

    private SubsystemConstants() {
    }
}
