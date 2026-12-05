package org.firstinspires.ftc.teamcode.pathing;

import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;

/** Cubic Bézier path segment with two draggable control points. */
public final class BezierPathSegment extends PathSegment {
    private final Pose2d p0;
    private final Pose2d p1;
    private final Pose2d p2;
    private final Pose2d p3;

    public BezierPathSegment(Pose2d p0, Pose2d p1, Pose2d p2, Pose2d p3) {
        if (p0 == null || p1 == null || p2 == null || p3 == null) {
            throw new IllegalArgumentException("All Bézier control points are required");
        }
        this.p0 = p0;
        this.p1 = p1;
        this.p2 = p2;
        this.p3 = p3;
    }

    @Override
    public Pose2d positionAt(double t) {
        double u = 1.0 - t;
        double b0 = u * u * u;
        double b1 = 3.0 * u * u * t;
        double b2 = 3.0 * u * t * t;
        double b3 = t * t * t;
        return new Pose2d(
                b0 * p0.getX() + b1 * p1.getX() + b2 * p2.getX() + b3 * p3.getX(),
                b0 * p0.getY() + b1 * p1.getY() + b2 * p2.getY() + b3 * p3.getY(),
                0.0);
    }

    @Override
    public double[] tangentAt(double t) {
        double u = 1.0 - t;
        double dx = 3.0 * u * u * (p1.getX() - p0.getX())
                + 6.0 * u * t * (p2.getX() - p1.getX())
                + 3.0 * t * t * (p3.getX() - p2.getX());
        double dy = 3.0 * u * u * (p1.getY() - p0.getY())
                + 6.0 * u * t * (p2.getY() - p1.getY())
                + 3.0 * t * t * (p3.getY() - p2.getY());
        double magnitude = Math.hypot(dx, dy);
        if (magnitude < 1.0e-9) {
            return new double[] {1.0, 0.0};
        }
        return new double[] {dx / magnitude, dy / magnitude};
    }

    @Override
    public double approximateLength() {
        double length = 0.0;
        Pose2d previous = positionAt(0.0);
        for (int i = 1; i <= 40; i++) {
            Pose2d current = positionAt(i / 40.0);
            length += previous.distanceTo(current);
            previous = current;
        }
        return length;
    }

    @Override
    public Pose2d startPose() {
        return p0;
    }

    @Override
    public Pose2d endPose() {
        return p3;
    }

    public Pose2d getControlPoint1() {
        return p1;
    }

    public Pose2d getControlPoint2() {
        return p2;
    }
}
