package org.firstinspires.ftc.teamcode.swerve.localization;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Constants.PinpointConstants;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveMath;

/**
 * Localization adapter for the GoBilda Pinpoint two-wheel odometry computer.
 *
 * <p>The Pinpoint coordinate convention is intentionally the same as this
 * project's swerve convention: +X forward, +Y left and positive heading
 * counter-clockwise.  The adapter converts the sensor's distance output to
 * metres and caches a finite-difference velocity for the path follower.</p>
 */
public class PinpointLocalizer implements Localization {
    private final GoBildaPinpointDriver pinpoint;
    private final int maxInvalidUpdates;

    private Pose2d pose = new Pose2d();
    private Pose2d velocity = new Pose2d();
    private Pose2d previousPose = new Pose2d();
    private long previousUpdateNanos;
    private int consecutiveInvalidUpdates;
    private boolean healthy;
    private boolean initializationFailed;
    private GoBildaPinpointDriver.DeviceStatus lastDeviceStatus;

    public PinpointLocalizer(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, PinpointConstants.kHardwareName);
        maxInvalidUpdates = Math.max(1, PinpointConstants.kMaxConsecutiveInvalidUpdates);
        configure();
        try {
            // Recalibrate the Pinpoint IMU while the robot is stationary during init.
            pinpoint.resetPosAndIMU();
        } catch (RuntimeException ignored) {
            consecutiveInvalidUpdates = maxInvalidUpdates;
            healthy = false;
            initializationFailed = true;
        }
        resetPose(new Pose2d());
    }

    @Override
    public void update() {
        try {
            pinpoint.update();
            // A Pinpoint that is calibrating, cannot see a pod, or reports a bad
            // read still returns finite numbers (often a frozen or zero pose),
            // so a finite check alone would call it healthy.
            lastDeviceStatus = pinpoint.getDeviceStatus();
            if (lastDeviceStatus != GoBildaPinpointDriver.DeviceStatus.READY) {
                rejectUpdate();
                return;
            }
            Pose2D sensorPose = pinpoint.getPosition();
            double x = sensorPose.getX(DistanceUnit.METER);
            double y = sensorPose.getY(DistanceUnit.METER);
            double heading = sensorPose.getHeading(AngleUnit.RADIANS);
            if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
                rejectUpdate();
                return;
            }

            Pose2d newPose = new Pose2d(x, y, heading);
            // dt is measured from the last *accepted* pose, not the last call.
            // After a rejected read, previousPose is two loops old, so dividing
            // by one loop's time would roughly double the velocity estimate.
            long now = System.nanoTime();
            double dt = previousUpdateNanos == 0L
                    ? 0.0 : (now - previousUpdateNanos) * 1.0e-9;
            previousUpdateNanos = now;
            if (dt >= PinpointConstants.kMinimumVelocityDtSeconds) {
                double headingDelta = SwerveMath.angleDifferenceRad(
                        newPose.getHeading(), previousPose.getHeading());
                velocity = new Pose2d(
                        (newPose.getX() - previousPose.getX()) / dt,
                        (newPose.getY() - previousPose.getY()) / dt,
                        headingDelta / dt);
            } else {
                velocity = new Pose2d();
            }
            pose = newPose;
            previousPose = newPose;
            consecutiveInvalidUpdates = 0;
            healthy = true;
        } catch (RuntimeException ignored) {
            rejectUpdate();
        }
    }

    @Override
    public Pose2d getPose() {
        return pose;
    }

    @Override
    public Pose2d getVelocity() {
        return velocity;
    }

    @Override
    public void resetPose(Pose2d newPose) {
        if (newPose == null || !newPose.isFinite()) {
            throw new IllegalArgumentException("Pinpoint pose must be finite");
        }
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.METER,
                newPose.getX(),
                newPose.getY(),
                AngleUnit.RADIANS,
                newPose.getHeading()));
        pose = newPose;
        previousPose = newPose;
        velocity = new Pose2d();
        previousUpdateNanos = System.nanoTime();
        consecutiveInvalidUpdates = 0;
        healthy = !initializationFailed;
    }

    @Override
    public boolean isHealthy() {
        return healthy && consecutiveInvalidUpdates < maxInvalidUpdates;
    }

    @Override
    public String getStatus() {
        String device = lastDeviceStatus == null ? "unknown" : lastDeviceStatus.name();
        return isHealthy()
                ? "OK (" + device + ")"
                : "FAULT (device " + device
                        + ", invalid updates: " + consecutiveInvalidUpdates + ")";
    }

    public GoBildaPinpointDriver getPinpoint() {
        return pinpoint;
    }

    private void configure() {
        if (!Double.isFinite(PinpointConstants.kXPodOffsetMm)
                || !Double.isFinite(PinpointConstants.kYPodOffsetMm)
                || !Double.isFinite(PinpointConstants.kYawScalar)
                || PinpointConstants.kYawScalar <= 0.0) {
            throw new IllegalArgumentException(
                    "Pinpoint offsets and yaw scalar must be finite; yaw scalar must be positive");
        }
        pinpoint.setOffsets(
                PinpointConstants.kXPodOffsetMm,
                PinpointConstants.kYPodOffsetMm,
                DistanceUnit.MM);

        if (PinpointConstants.kUseCustomEncoderResolution) {
            if (!Double.isFinite(PinpointConstants.kCustomEncoderTicksPerMm)
                    || PinpointConstants.kCustomEncoderTicksPerMm <= 0.0) {
                throw new IllegalArgumentException("Custom Pinpoint encoder resolution is invalid");
            }
            pinpoint.setEncoderResolution(
                    PinpointConstants.kCustomEncoderTicksPerMm, DistanceUnit.MM);
        } else {
            pinpoint.setEncoderResolution(
                    GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        }

        pinpoint.setEncoderDirections(
                encoderDirection(PinpointConstants.kForwardEncoderReversed),
                encoderDirection(PinpointConstants.kStrafeEncoderReversed));
        pinpoint.setYawScalar(PinpointConstants.kYawScalar);
    }

    private GoBildaPinpointDriver.EncoderDirection encoderDirection(boolean reversed) {
        return reversed
                ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD;
    }

    private void rejectUpdate() {
        consecutiveInvalidUpdates++;
        if (consecutiveInvalidUpdates >= maxInvalidUpdates) {
            healthy = false;
        }
    }
}
