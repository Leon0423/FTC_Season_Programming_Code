package org.firstinspires.ftc.teamcode.swerveutil;

public final class SwerveMath {
    private SwerveMath() {
    }

    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public static double applyDeadband(double value, double deadband) {
        return Math.abs(value) > deadband ? value : 0.0;
    }

    public static double normalizeRadians(double angle) {
        double wrapped = Math.IEEEremainder(angle, 2.0 * Math.PI);
        if (wrapped >= Math.PI) {
            wrapped -= 2.0 * Math.PI;
        }
        if (wrapped < -Math.PI) {
            wrapped += 2.0 * Math.PI;
        }
        return wrapped;
    }

    public static double normalizeRadiansZeroToTwoPi(double angle) {
        double wrapped = angle % (2.0 * Math.PI);
        return wrapped < 0.0 ? wrapped + 2.0 * Math.PI : wrapped;
    }

    public static double angleDifferenceRad(double target, double current) {
        return Math.atan2(Math.sin(target - current), Math.cos(target - current));
    }
}
