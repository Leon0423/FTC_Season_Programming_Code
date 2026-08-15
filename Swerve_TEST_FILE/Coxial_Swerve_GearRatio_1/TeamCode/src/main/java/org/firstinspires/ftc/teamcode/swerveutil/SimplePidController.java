package org.firstinspires.ftc.teamcode.swerveutil;

public class SimplePidController {
    private final double kP;
    private final double kI;
    private final double kD;
    private final double integralMin;
    private final double integralMax;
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
        double dt = firstRun ? 0.0 : Math.min(0.1, Math.max(0.0, (now - previousTimeNs) * 1e-9));
        previousTimeNs = now;

        double derivative = 0.0;
        if (!firstRun && dt > 1e-6) {
            integral = SwerveMath.clamp(integral + error * dt, integralMin, integralMax);
            derivative = (error - previousError) / dt;
        }

        firstRun = false;
        previousError = error;
        return kP * error + kI * integral + kD * derivative;
    }

    public void reset() {
        integral = 0.0;
        previousError = 0.0;
        previousTimeNs = System.nanoTime();
        firstRun = true;
    }
}
