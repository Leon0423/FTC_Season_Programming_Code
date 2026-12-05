package org.firstinspires.ftc.teamcode.pathing;

import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;

/** Straight-line path segment. */
public final class LinePathSegment extends PathSegment {
    private final Pose2d start;
    private final Pose2d end;
    private final double dx;
    private final double dy;
    private final double length;

    public LinePathSegment(Pose2d start, Pose2d end) {
        if (start == null || end == null) {
            throw new IllegalArgumentException("Line endpoints are required");
        }
        this.start = start;
        this.end = end;
        dx = end.getX() - start.getX();
        dy = end.getY() - start.getY();
        length = Math.hypot(dx, dy);
    }

    @Override
    public Pose2d positionAt(double t) {
        return new Pose2d(
                start.getX() + dx * t,
                start.getY() + dy * t,
                0.0);
    }

    @Override
    public double[] tangentAt(double t) {
        if (length < 1.0e-9) {
            return new double[] {1.0, 0.0};
        }
        return new double[] {dx / length, dy / length};
    }

    @Override
    public double approximateLength() {
        return length;
    }

    @Override
    public Pose2d startPose() {
        return start;
    }

    @Override
    public Pose2d endPose() {
        return end;
    }
}
