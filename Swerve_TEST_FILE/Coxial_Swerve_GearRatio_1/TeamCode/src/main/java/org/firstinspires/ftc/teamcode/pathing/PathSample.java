package org.firstinspires.ftc.teamcode.pathing;

import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;

/** A point sampled from a path, including its travel direction and constraints. */
public final class PathSample {
    public final Pose2d pose;
    public final double tangentX;
    public final double tangentY;
    public final double distanceAlongPath;
    public final double segmentProgress;
    public final double maxVelocityMetersPerSecond;
    public final double endVelocityMetersPerSecond;

    public PathSample(Pose2d pose,
                      double tangentX,
                      double tangentY,
                      double distanceAlongPath,
                      double segmentProgress,
                      double maxVelocityMetersPerSecond,
                      double endVelocityMetersPerSecond) {
        this.pose = pose;
        this.tangentX = tangentX;
        this.tangentY = tangentY;
        this.distanceAlongPath = distanceAlongPath;
        this.segmentProgress = segmentProgress;
        this.maxVelocityMetersPerSecond = maxVelocityMetersPerSecond;
        this.endVelocityMetersPerSecond = endVelocityMetersPerSecond;
    }
}
