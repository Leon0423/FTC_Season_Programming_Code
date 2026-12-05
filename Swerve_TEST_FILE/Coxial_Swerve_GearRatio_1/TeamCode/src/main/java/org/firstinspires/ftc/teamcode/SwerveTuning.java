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

    // 一般駕駛與 init 對齊的最大轉向輸出。init 建議比一般駕駛保守。
    public static double turnMaxOutput = Constants.ModuleConstants.kTurnMaxOutput;
    public static double turnInitMaxOutput = Constants.ModuleConstants.kTurnInitMaxOutput;

    // 目標附近的停止區間，以及 I 項上下限，避免 CRServo 抖動或積分爆掉。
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

    // ===== TeleOp 速度倍率 =====

    // TeleOp 速度倍率。測試初期請低速，確認沒有輪子方向錯誤再逐步加大。
    public static double teleopTranslationMultiplierStep = 0.05; // TODO: driver tuning value.
    public static double teleopRotationMultiplierStep = 0.05; // TODO: driver tuning value.
    public static double teleopMinMultiplier = 0.10; // TODO: minimum safe driver speed.
    public static double teleopInitialTranslationMultiplier = 0.35; // TODO: initial driver speed.
    public static double teleopInitialRotationMultiplier = 0.35; // TODO: initial driver turn speed.
}
