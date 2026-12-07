package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.swerve.SwervePod;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.PidfGains;

@Configurable
public final class SwerveTuning {
    private SwerveTuning() {
    }

    // 這個 class 會出現在 Panels 的 Configurable 頁面。
    // 調 PID 時改這裡的數值，程式每個 loop 會讀最新值，不需要重新部署。

    // ===== Turning PID =====

    // Turning PIDF：每顆 pod 各一組，控制 CRServo 轉到目標輪角。先從 P 開始調，I/D 初期通常維持 0。
    // ! 誤差單位是 rad：P = power / rad，I = power / (rad·s)，D = power / (rad/s)，F = power（0~1）。
    // * F 是靜摩擦前饋：誤差在 deadband 外時額外輸出 sign(誤差) × F，讓小誤差也推得動 servo。
    // 調好後把數值抄回 Constants.DriveConstants 2-3，下次開機才會保留。
    public static double flTurnP = DriveConstants.kFrontLeftTurnP;
    public static double flTurnI = DriveConstants.kFrontLeftTurnI;
    public static double flTurnD = DriveConstants.kFrontLeftTurnD;
    public static double flTurnF = DriveConstants.kFrontLeftTurnF;

    public static double frTurnP = DriveConstants.kFrontRightTurnP;
    public static double frTurnI = DriveConstants.kFrontRightTurnI;
    public static double frTurnD = DriveConstants.kFrontRightTurnD;
    public static double frTurnF = DriveConstants.kFrontRightTurnF;

    public static double blTurnP = DriveConstants.kBackLeftTurnP;
    public static double blTurnI = DriveConstants.kBackLeftTurnI;
    public static double blTurnD = DriveConstants.kBackLeftTurnD;
    public static double blTurnF = DriveConstants.kBackLeftTurnF;

    public static double brTurnP = DriveConstants.kBackRightTurnP;
    public static double brTurnI = DriveConstants.kBackRightTurnI;
    public static double brTurnD = DriveConstants.kBackRightTurnD;
    public static double brTurnF = DriveConstants.kBackRightTurnF;

    // ===== 輸出百分比（全速 = 100%）=====
    // 轉向 CRServo 最大輸出：一般駕駛 / init 對齊。
    public static double turnMaxOutputPercent = Constants.ModuleConstants.kTurnMaxOutputPercent;
    public static double turnInitMaxOutputPercent = Constants.ModuleConstants.kTurnInitMaxOutputPercent;
    // Drive motor 最大輸出（auto 與 TeleOp 都會乘上這個 %）。
    public static double driveMaxOutputPercent = Constants.ModuleConstants.kDriveMaxOutputPercent;

    // 目標附近的停止區間（四顆共用），以及 I 項上下限，避免 CRServo 抖動或積分爆掉。
    public static double turnDeadbandDeg = Math.toDegrees(Constants.ModuleConstants.kTurnDeadbandRad);
    public static double turnIntegralMin = Constants.ModuleConstants.kTurnIntegralMin;
    public static double turnIntegralMax = Constants.ModuleConstants.kTurnIntegralMax;

    // ===== Drive PID =====

    // Drive PID 先關閉。等輪角、方向、offset 都確認後，再考慮速度閉迴路。
    public static boolean enableDrivePID = Constants.ModuleConstants.kEnableDrivePID;
    // 輪子轉向未到位時，drive 速度乘上 cos(轉向誤差)，避免往錯的方向拖車。
    public static boolean enableCosineCompensation = Constants.ModuleConstants.kEnableCosineCompensation;
    public static double driveP = Constants.ModuleConstants.kDriveP;
    public static double driveI = Constants.ModuleConstants.kDriveI;
    public static double driveD = Constants.ModuleConstants.kDriveD;

    // ===== TeleOp 速度百分比（全速 = 100%）=====

    // TeleOp 開場的平移 / 旋轉速度。比賽中可用 dpad 上下（平移）、左右（旋轉）調整。
    // 公式：速度 = 搖桿 × (百分比 / 100) × 物理最高速。
    public static double teleopDrivePercent = 100.0; // 平移全速的 %
    public static double teleopTurnPercent = 100.0;  // 旋轉全速的 %
    public static double teleopPercentStep = 5.0;    // dpad 每按一下加減幾 %
    public static double teleopMinPercent = 10.0;    // dpad 最多降到幾 %

    // Heading hold：右搖桿放開、只平移時，用 IMU 鎖住車頭方向，修正直走時慢慢偏斜。
    // headingHoldP 單位：每 1 rad 誤差給多少 rad/s 的旋轉指令。
    public static boolean enableHeadingHold = true;
    public static double headingHoldP = 4.0; // TODO: tune; raise until straight drive stays straight, lower if it wobbles.
    public static double headingHoldMaxRadPerSec = 3.0; // TODO: tune correction limit.
    public static double headingHoldDeadbandDeg = 0.5;

    // ===== 每顆 pod 的 PIDF 讀寫（方法不會出現在 Panels）=====

    /** 讀取某顆 pod 目前的轉向 PIDF（每圈呼叫，Panels 改值會即時生效）。 */
    public static PidfGains getTurnGains(SwervePod pod) {
        switch (pod) {
            case FR:
                return new PidfGains(frTurnP, frTurnI, frTurnD, frTurnF);
            case BL:
                return new PidfGains(blTurnP, blTurnI, blTurnD, blTurnF);
            case BR:
                return new PidfGains(brTurnP, brTurnI, brTurnD, brTurnF);
            case FL:
            default:
                return new PidfGains(flTurnP, flTurnI, flTurnD, flTurnF);
        }
    }

    /** 寫入某顆 pod 的轉向 PIDF（AutoTune 測試時暫時覆蓋、結束後還原用）。 */
    public static void setTurnGains(SwervePod pod, PidfGains gains) {
        switch (pod) {
            case FR:
                frTurnP = gains.p;
                frTurnI = gains.i;
                frTurnD = gains.d;
                frTurnF = gains.f;
                break;
            case BL:
                blTurnP = gains.p;
                blTurnI = gains.i;
                blTurnD = gains.d;
                blTurnF = gains.f;
                break;
            case BR:
                brTurnP = gains.p;
                brTurnI = gains.i;
                brTurnD = gains.d;
                brTurnF = gains.f;
                break;
            case FL:
            default:
                flTurnP = gains.p;
                flTurnI = gains.i;
                flTurnD = gains.d;
                flTurnF = gains.f;
                break;
        }
    }
}
