package org.firstinspires.ftc.teamcode.swerve.localization;

import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;

/** Common pose source used by autonomous path followers. */
public interface Localization {
    /** Read the sensor and update the cached pose. */
    void update();

    /** Current field-relative pose in metres and radians. */
    Pose2d getPose();

    /** Current field-relative velocity in metres/sec and radians/sec. */
    Pose2d getVelocity();

    /** Set the current pose without changing the hardware mounting. */
    void resetPose(Pose2d pose);

    /** True when the latest sensor update is usable for control. */
    boolean isHealthy();

    /** Human-readable status for Driver Station telemetry. */
    String getStatus();
}
