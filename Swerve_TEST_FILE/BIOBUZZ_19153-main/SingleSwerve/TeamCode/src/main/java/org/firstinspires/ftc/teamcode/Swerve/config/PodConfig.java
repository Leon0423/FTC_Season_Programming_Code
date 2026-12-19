package org.firstinspires.ftc.teamcode.Swerve.config;

/**
 * 單顆 Swerve pod 的全部設定（硬體名稱、方向、編碼器電壓範圍、offset、PIDF）
 *
 *   由 Constants.DriveConstants 組好四顆（kFrontLeftPod …），
 *   SwerveSubsystem 與 pedro.Constants 都用同一份，避免兩邊參數寫不一樣。
 *
 * 檔案分區：
 *   1. 欄位：名稱
 *   2. 欄位：方向
 *   3. 欄位：絕對編碼器（電壓範圍、offset）
 *   4. 欄位：轉向 PIDF
 *   5. 建構子
 */
public final class PodConfig {

    // =====================================================================
    // 1. 欄位：名稱
    // =====================================================================

    public final String podName;           // pod 代號（telemetry 用，例如 "FL"）
    public final String driveMotorName;    // Robot Configuration 名稱
    public final String turnServoName;
    public final String turnEncoderName;

    // =====================================================================
    // 2. 欄位：方向
    // =====================================================================

    public final boolean driveMotorReversed;
    public final boolean turnServoReversed;
    public final boolean absoluteEncoderReversed;

    // =====================================================================
    // 3. 欄位：絕對編碼器
    // =====================================================================

    public final double analogMinVolts;      // 單位 V：量到的最低電壓 = 0°
    public final double analogMaxVolts;      // 單位 V：量到的最高電壓 = 360°
    public final double fallbackOffsetDeg;   // 單位 deg：Saved Preferences 沒有值時用的 offset
    public final String offsetPrefKey;       // Saved Preferences 的 key（存 rad，結尾 _rad）

    // =====================================================================
    // 4. 欄位：轉向 PIDF
    // =====================================================================

    public final PidfGains turnPidf;

    // =====================================================================
    // 5. 建構子
    // =====================================================================

    public PodConfig(String podName,
                     String driveMotorName, String turnServoName, String turnEncoderName,
                     boolean driveMotorReversed, boolean turnServoReversed,
                     boolean absoluteEncoderReversed,
                     double analogMinVolts, double analogMaxVolts,
                     double fallbackOffsetDeg, String offsetPrefKey,
                     PidfGains turnPidf) {
        // 5-1 名稱
        this.podName = podName;
        this.driveMotorName = driveMotorName;
        this.turnServoName = turnServoName;
        this.turnEncoderName = turnEncoderName;

        // 5-2 方向
        this.driveMotorReversed = driveMotorReversed;
        this.turnServoReversed = turnServoReversed;
        this.absoluteEncoderReversed = absoluteEncoderReversed;

        // 5-3 絕對編碼器
        this.analogMinVolts = analogMinVolts;
        this.analogMaxVolts = analogMaxVolts;
        this.fallbackOffsetDeg = fallbackOffsetDeg;
        this.offsetPrefKey = offsetPrefKey;

        // 5-4 PIDF
        this.turnPidf = turnPidf;
    }
}
