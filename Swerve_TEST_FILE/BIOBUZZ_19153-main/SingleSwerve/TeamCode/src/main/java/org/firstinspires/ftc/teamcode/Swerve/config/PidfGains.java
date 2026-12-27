package org.firstinspires.ftc.teamcode.Swerve.config;

/**
 * 轉向 PIDF 增益（每顆 pod 各一組）
 *
 *   單位（誤差一律以 rad 計）：
 *     kP：power / rad
 *     kI：power / (rad·s)
 *     kD：power / (rad/s)
 *     kF：power（靜摩擦前饋：誤差超過死區時，輸出再加 kF × |驅動功率| × sign(誤差)）
 * ! 驅動功率 = 0 時 kF 沒有作用（包含 Test_4 的 runTurnOnly），只剩 kP / kI / kD
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 工具方法
 */
public final class PidfGains {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    public final double kP;   // power / rad
    public final double kI;   // power / (rad·s)
    public final double kD;   // power / (rad/s)
    public final double kF;   // power，範圍 0 ~ 1

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public PidfGains(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
    }

    // =====================================================================
    // 3. 工具方法
    // =====================================================================

    @Override
    public String toString() {
        return String.format("P=%.4f I=%.4f D=%.4f F=%.4f", kP, kI, kD, kF);
    }
}
