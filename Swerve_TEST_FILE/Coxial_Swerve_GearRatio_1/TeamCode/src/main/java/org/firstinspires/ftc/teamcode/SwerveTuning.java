package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public final class SwerveTuning {
    private SwerveTuning() {
    }

    // 這個 class 會出現在 Panels 的 Configurable 頁面。
    // 調 PID 時改這裡的數值，程式每個 loop 會讀最新值，不需要重新部署。

    // ===== Turning PID =====

    // Turning PID：控制 CRServo 轉到目標輪角。先從 P 開始調，I/D 初期通常維持 0。
    public static double turnP = Constants.ModuleConstants.kTurnP;
    public static double turnI = Constants.ModuleConstants.kTurnI;
    public static double turnD = Constants.ModuleConstants.kTurnD;

    // ===== 輸出百分比（全速 = 100%）=====
    // 轉向 CRServo 最大輸出：一般駕駛 / init 對齊。
    public static double turnMaxOutputPercent = Constants.ModuleConstants.kTurnMaxOutputPercent;
    public static double turnInitMaxOutputPercent = Constants.ModuleConstants.kTurnInitMaxOutputPercent;
    // Drive motor 最大輸出（auto 與 TeleOp 都會乘上這個 %）。
    public static double driveMaxOutputPercent = Constants.ModuleConstants.kDriveMaxOutputPercent;

    // 目標附近的停止區間，以及 I 項上下限，避免 CRServo 抖動或積分爆掉。
    public static double turnStaticOutput = Constants.ModuleConstants.kTurnStaticOutput;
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
}
