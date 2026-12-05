package org.firstinspires.ftc.teamcode.pathing;

import org.firstinspires.ftc.teamcode.swerve.swerveutil.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;

/**
 * Dependency-free seam for a future Pedro Pathing implementation.
 * A Pedro-specific module can translate its Localizer and drivetrain output
 * into this contract without changing the Autonomous OpMode.
 */
public interface PedroCommandAdapter {
    void follow(PathSequence path);

    void update(Pose2d pose, Pose2d velocity, double dtSeconds);

    ChassisSpeeds getRobotRelativeCommand();

    boolean isBusy();

    boolean isFinished();

    boolean isTimedOut();

    double getProgress();

    default void setHoldEnd(boolean holdEnd) {
        // Optional until the selected Pedro release exposes end holding.
    }

    default boolean isHoldingEnd() {
        return false;
    }

    void stop();
}
