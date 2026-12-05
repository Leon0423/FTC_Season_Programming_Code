package org.firstinspires.ftc.teamcode.swerve.swerveutil;

public class SlewRateLimiter {
    private final double rateLimit;
    private double previousValue;
    private long previousTimeNs;
    private boolean firstRun = true;

    public SlewRateLimiter(double rateLimit) {
        if (!Double.isFinite(rateLimit) || rateLimit < 0.0) {
            throw new IllegalArgumentException("Slew rate limit must be finite and non-negative");
        }
        this.rateLimit = rateLimit;
        previousTimeNs = System.nanoTime();
    }

    public double calculate(double input) {
        // A malformed gamepad/config value must not poison previousValue with
        // NaN and make every following loop invalid.
        if (!Double.isFinite(input)) {
            input = 0.0;
        }
        long now = System.nanoTime();
        if (firstRun) {
            // 第一次直接接受輸入，之後才開始限制變化速度。
            firstRun = false;
            previousTimeNs = now;
            previousValue = input;
            return input;
        }

        double dt = Math.min(0.1, Math.max(0.0, (now - previousTimeNs) * 1e-9));
        previousTimeNs = now;
        // 限制每秒最大變化量，讓搖桿突然推到底時車身不會瞬間抽動。
        double maxDelta = rateLimit * dt;
        previousValue += SwerveMath.clamp(input - previousValue, -maxDelta, maxDelta);
        return previousValue;
    }

    public void reset(double value) {
        previousValue = Double.isFinite(value) ? value : 0.0;
        previousTimeNs = System.nanoTime();
        firstRun = false;
    }
}
