package org.firstinspires.ftc.teamcode.Swerve.auto;

/**
 * 場地座標的底盤速度（控制器輸出）
 *
 *   vx / vy 是場地座標（Pedro 座標：+x、+y、逆時針為正），不是車子座標；
 *   送給 swerve.drive(vx, vy, omega, true, dt) 時要用 fieldRelative = true。
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 工具方法
 */
public final class FieldSpeeds {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    public final double vxMps;            // 場地 x 方向速度，單位 m/s
    public final double vyMps;            // 場地 y 方向速度，單位 m/s
    public final double omegaRadPerSec;   // 角速度，單位 rad/s，逆時針為正

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public FieldSpeeds(double vxMps, double vyMps, double omegaRadPerSec) {
        this.vxMps = vxMps;
        this.vyMps = vyMps;
        this.omegaRadPerSec = omegaRadPerSec;
    }

    /** 全部為 0（停車） */
    public static FieldSpeeds zero() {
        return new FieldSpeeds(0.0, 0.0, 0.0);
    }

    // =====================================================================
    // 3. 工具方法
    // =====================================================================

    /** 平移速度大小，單位 m/s */
    public double getSpeedMps() {
        return Math.hypot(vxMps, vyMps);
    }

    @Override
    public String toString() {
        return String.format("FieldSpeeds(vx=%.3f m/s, vy=%.3f m/s, omega=%.3f rad/s)",
                vxMps, vyMps, omegaRadPerSec);
    }
}
