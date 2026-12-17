package org.firstinspires.ftc.teamcode.Swerve.config;

/**
 * 轉向 PIDF 增益（每顆 pod 各一組；誤差一律以 rad 計）
 *
 *   kP：power / rad
 *   kI：power / (rad·s)
 *   kD：power / (rad/s)
 *   kF：power（靜摩擦前饋：誤差超過死區時，輸出再加 kF × sign(誤差)），範圍 0 ~ 1
 *
 *   * 進入死區時積分會清零，I 只在追角度的過程中累積
 */
public final class PidfGains {

    public final double kP;   // power / rad
    public final double kI;   // power / (rad·s)
    public final double kD;   // power / (rad/s)
    public final double kF;   // power，範圍 0 ~ 1

    public PidfGains(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
    }

    @Override
    public String toString() {
        return String.format("P=%.4f I=%.4f D=%.4f F=%.4f", kP, kI, kD, kF);
    }
}
