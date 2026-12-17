package org.firstinspires.ftc.teamcode.Swerve.config;

/**
 * 單顆 Swerve pod 的全部設定：硬體名稱、方向、編碼器電壓範圍、offset、轉向 PIDF
 *
 * 由 Constants.DriveConstants 組好四顆（kFrontLeftPod …），
 * SwerveSubsystem 與 pedro.Constants 都用同一份，避免兩邊參數寫不一樣
 *
 * ! 絕對編碼器方向一律跟著轉向伺服（turnServoReversed），
 * ! 兩者不一致時 PID 回授相反，輪子會一直轉
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 */
public final class PodConfig {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 名稱（要跟 Robot Configuration 一致）
    public final String podName;             // pod 代號（telemetry 用，例如 "FL"）
    public final String driveMotorName;
    public final String turnServoName;
    public final String turnEncoderName;

    // 1-2 方向
    public final boolean driveMotorReversed;
    public final boolean turnServoReversed;

    // 1-3 絕對編碼器
    public final double analogMinVolts;      // 單位 V，量到的最低電壓 = 0°
    public final double analogMaxVolts;      // 單位 V，量到的最高電壓 = 360°
    public final double fallbackOffsetDeg;   // 單位 deg，範圍 0 ~ 360，Saved Preferences 沒有值時用
    public final String offsetPrefKey;       // Saved Preferences 的 key（存 rad，結尾 _rad）

    // 1-4 轉向 PIDF
    public final PidfGains turnPidf;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public PodConfig(String podName,
                     String driveMotorName, String turnServoName, String turnEncoderName,
                     boolean driveMotorReversed, boolean turnServoReversed,
                     double analogMinVolts, double analogMaxVolts,
                     double fallbackOffsetDeg, String offsetPrefKey,
                     PidfGains turnPidf) {
        this.podName = podName;
        this.driveMotorName = driveMotorName;
        this.turnServoName = turnServoName;
        this.turnEncoderName = turnEncoderName;
        this.driveMotorReversed = driveMotorReversed;
        this.turnServoReversed = turnServoReversed;
        this.analogMinVolts = analogMinVolts;
        this.analogMaxVolts = analogMaxVolts;
        this.fallbackOffsetDeg = fallbackOffsetDeg;
        this.offsetPrefKey = offsetPrefKey;
        this.turnPidf = turnPidf;
    }
}
