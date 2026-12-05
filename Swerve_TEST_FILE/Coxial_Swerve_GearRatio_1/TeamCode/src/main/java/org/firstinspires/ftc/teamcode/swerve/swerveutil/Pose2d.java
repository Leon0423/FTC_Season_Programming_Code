package org.firstinspires.ftc.teamcode.swerve.swerveutil;

/**
 * A small immutable 2D pose/value type used by localization and pathing.
 * Positions are metres and heading is radians.  When used as a velocity,
 * x/y are metres per second and heading is radians per second.
 */
public final class Pose2d {
    private final double x;
    private final double y;
    private final double heading;

    public Pose2d() {
        this(0.0, 0.0, 0.0);
    }

    public Pose2d(double x, double y, double heading) {
        this.x = finiteOrZero(x);
        this.y = finiteOrZero(y);
        this.heading = finiteOrZero(heading);
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public double getHeading() {
        return heading;
    }

    public double distanceTo(Pose2d other) {
        return Math.hypot(other.x - x, other.y - y);
    }

    public double headingErrorTo(Pose2d other) {
        return SwerveMath.angleDifferenceRad(other.heading, heading);
    }

    public Pose2d withX(double newX) {
        return new Pose2d(newX, y, heading);
    }

    public Pose2d withY(double newY) {
        return new Pose2d(x, newY, heading);
    }

    public Pose2d withHeading(double newHeading) {
        return new Pose2d(x, y, newHeading);
    }

    public boolean isFinite() {
        return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
    }

    @Override
    public String toString() {
        return String.format("(%.3f, %.3f, %.1f deg)", x, y, Math.toDegrees(heading));
    }

    private static double finiteOrZero(double value) {
        return Double.isFinite(value) ? value : 0.0;
    }
}
