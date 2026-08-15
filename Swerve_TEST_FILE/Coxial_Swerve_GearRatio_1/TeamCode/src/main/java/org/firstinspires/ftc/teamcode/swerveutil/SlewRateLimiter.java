package org.firstinspires.ftc.teamcode.swerveutil;

public class SlewRateLimiter {
    private final double rateLimit;
    private double previousValue;
    private long previousTimeNs;
    private boolean firstRun = true;

    public SlewRateLimiter(double rateLimit) {
        this.rateLimit = rateLimit;
        previousTimeNs = System.nanoTime();
    }

    public double calculate(double input) {
        long now = System.nanoTime();
        if (firstRun) {
            firstRun = false;
            previousTimeNs = now;
            previousValue = input;
            return input;
        }

        double dt = Math.min(0.1, Math.max(0.0, (now - previousTimeNs) * 1e-9));
        previousTimeNs = now;
        double maxDelta = rateLimit * dt;
        previousValue += SwerveMath.clamp(input - previousValue, -maxDelta, maxDelta);
        return previousValue;
    }

    public void reset(double value) {
        previousValue = value;
        previousTimeNs = System.nanoTime();
        firstRun = false;
    }
}
