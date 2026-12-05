package org.firstinspires.ftc.teamcode.pathing;

import org.firstinspires.ftc.teamcode.swerve.swerveutil.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;

/** Common contract allowing the path follower implementation to be replaced. */
public interface PathFollowerBackend {
    void follow(PathSequence path);

    void update(Pose2d pose, Pose2d velocity, double dtSeconds);

    ChassisSpeeds getRobotRelativeCommand();

    boolean isBusy();

    boolean isFinished();

    boolean isTimedOut();

    double getProgress();

    /**
     * Keep correcting toward the final pose after the path is complete.
     * The default is false so existing autonomous loops finish normally.
     */
    default void setHoldEnd(boolean holdEnd) {
        // Backends that do not implement end holding can retain stop-on-finish behavior.
    }

    /** True while a backend is intentionally holding its final pose. */
    default boolean isHoldingEnd() {
        return false;
    }

    void stop();
}
