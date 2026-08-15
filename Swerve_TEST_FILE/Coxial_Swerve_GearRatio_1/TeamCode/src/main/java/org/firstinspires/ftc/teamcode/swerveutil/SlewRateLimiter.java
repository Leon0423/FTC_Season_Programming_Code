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
        previousValue = value;
        previousTimeNs = System.nanoTime();
        firstRun = false;
    }
}
