package org.firstinspires.ftc.teamcode.pathing;

import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveMath;

/** Base class for line and cubic Bézier path segments. */
public abstract class PathSegment {
    public enum HeadingMode {
        TANGENT,
        REVERSED_TANGENT,
        CONSTANT,
        LINEAR
    }

    private HeadingMode headingMode = HeadingMode.TANGENT;
    private double headingStart;
    private double headingEnd;
    private double maxVelocityMetersPerSecond = 0.50;
    private double endVelocityMetersPerSecond;
    // A segment end velocity only constrains the junction when it was set
    // explicitly. Unset intermediate segments flow into the next segment
    // without stopping; the final segment always ends at its end velocity
    // (0 by default).
    private boolean hasExplicitEndVelocity;

    public abstract Pose2d positionAt(double t);

    /** Unit tangent vector in field coordinates. */
    public abstract double[] tangentAt(double t);

    /** Arc length estimated by fixed subdivision. */
    public abstract double approximateLength();

    public abstract Pose2d startPose();

    public abstract Pose2d endPose();

    public final PathSample sample(double t, double distanceAlongPath) {
        double clampedT = SwerveMath.clamp(t, 0.0, 1.0);
        double[] tangent = tangentAt(clampedT);
        double heading = headingAt(clampedT, tangent);
        return new PathSample(
                new Pose2d(positionAt(clampedT).getX(), positionAt(clampedT).getY(), heading),
                tangent[0],
                tangent[1],
                distanceAlongPath,
                clampedT,
                maxVelocityMetersPerSecond,
                endVelocityMetersPerSecond);
    }

    public final PathSegment setHeadingTangent() {
        headingMode = HeadingMode.TANGENT;
        return this;
    }

    public final PathSegment setHeadingReversedTangent() {
        headingMode = HeadingMode.REVERSED_TANGENT;
        return this;
    }

    public final PathSegment setHeadingConstant(double heading) {
        headingMode = HeadingMode.CONSTANT;
        headingStart = heading;
        headingEnd = heading;
        return this;
    }

    public final PathSegment setHeadingLinear(double startHeading, double endHeading) {
        headingMode = HeadingMode.LINEAR;
        headingStart = startHeading;
        headingEnd = endHeading;
        return this;
    }

    public final PathSegment setMaxVelocity(double velocityMetersPerSecond) {
        if (!Double.isFinite(velocityMetersPerSecond) || velocityMetersPerSecond <= 0.0) {
            throw new IllegalArgumentException("Path velocity must be positive and finite");
        }
        maxVelocityMetersPerSecond = velocityMetersPerSecond;
        return this;
    }

    public final PathSegment setEndVelocity(double velocityMetersPerSecond) {
        if (!Double.isFinite(velocityMetersPerSecond) || velocityMetersPerSecond < 0.0) {
            throw new IllegalArgumentException("Path end velocity must be finite and non-negative");
        }
        endVelocityMetersPerSecond = velocityMetersPerSecond;
        hasExplicitEndVelocity = true;
        return this;
    }

    public final boolean hasExplicitEndVelocity() {
        return hasExplicitEndVelocity;
    }

    public final double getMaxVelocityMetersPerSecond() {
        return maxVelocityMetersPerSecond;
    }

    public final double getEndVelocityMetersPerSecond() {
        return endVelocityMetersPerSecond;
    }

    private double headingAt(double t, double[] tangent) {
        switch (headingMode) {
            case CONSTANT:
                return headingStart;
            case LINEAR:
                return SwerveMath.normalizeRadians(
                        headingStart + SwerveMath.angleDifferenceRad(headingEnd, headingStart) * t);
            case REVERSED_TANGENT:
                return Math.atan2(tangent[1], tangent[0]) + Math.PI;
            case TANGENT:
            default:
                return Math.atan2(tangent[1], tangent[0]);
        }
    }
}
