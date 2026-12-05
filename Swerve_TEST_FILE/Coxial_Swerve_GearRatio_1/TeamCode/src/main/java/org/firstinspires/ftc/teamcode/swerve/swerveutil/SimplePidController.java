package org.firstinspires.ftc.teamcode.swerve.swerveutil;

public class SimplePidController {
    private double kP;
    private double kI;
    private double kD;
    private double integralMin;
    private double integralMax;
    private double integral;
    private double previousError;
    private long previousTimeNs;
    private boolean firstRun = true;

    public SimplePidController(double kP, double kI, double kD,
                               double integralMin, double integralMax) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.integralMin = integralMin;
        this.integralMax = integralMax;
        previousTimeNs = System.nanoTime();
    }

    public double calculateFromError(double error) {
        long now = System.nanoTime();
        // dt 上限 0.1 秒，避免 OpMode 暫停或卡頓後 D/I 項突然被放大。
        double dt = firstRun ? 0.0 : Math.min(0.1, Math.max(0.0, (now - previousTimeNs) * 1e-9));
        previousTimeNs = now;

        double derivative = 0.0;
        if (!firstRun && dt > 1e-6) {
            // 積分限幅是 CRServo 位置控制的基本保護，避免被卡住時 I 項越累越大。
            integral = SwerveMath.clamp(integral + error * dt, integralMin, integralMax);
            derivative = (error - previousError) / dt;
        }

        firstRun = false;
        previousError = error;
        return kP * error + kI * integral + kD * derivative;
    }

    public void setGains(double kP, double kI, double kD, double integralMin, double integralMax) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.integralMin = integralMin;
        this.integralMax = integralMax;
        integral = SwerveMath.clamp(integral, integralMin, integralMax);
    }

    public void reset() {
        // 進入死區、故障、或重新錨定角度時會清掉 PID 記憶，避免舊誤差影響下一次輸出。
        integral = 0.0;
        previousError = 0.0;
        previousTimeNs = System.nanoTime();
        firstRun = true;
    }
}
