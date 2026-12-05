package org.firstinspires.ftc.teamcode.pathing;

import org.firstinspires.ftc.teamcode.swerve.swerveutil.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Rotation2d;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveMath;

/**
 * Small holonomic follower for the native Swerve stack.
 *
 * <p>The tangent velocity supplies path feed-forward while the pose errors
 * supply feedback.  It is deliberately independent of FTC hardware so it can
 * be exercised with recorded Pinpoint poses before running a robot.</p>
 */
public class OwnSwerveFollowerBackend implements PathFollowerBackend {
    private static final double DEFAULT_MAX_VELOCITY = 0.50;
    private static final double DEFAULT_MAX_ACCELERATION = 1.25;
    private static final double DEFAULT_MAX_ANGULAR_VELOCITY = 3.0;
    private static final double DEFAULT_MAX_ANGULAR_ACCELERATION = 5.0;
    private static final double DEFAULT_TRANSLATION_KP = 2.0;
    private static final double DEFAULT_HEADING_KP = 3.5;
    private static final double DEFAULT_POSITION_TOLERANCE = 0.035;
    private static final double DEFAULT_HEADING_TOLERANCE = Math.toRadians(3.0);
    private static final double DEFAULT_SLOWDOWN_DISTANCE = 0.30;
    private static final double DEFAULT_TIMEOUT_MULTIPLIER = 3.0;

    private final double maxVelocityMetersPerSecond;
    private final double maxAccelerationMetersPerSecondSquared;
    private final double maxAngularVelocityRadiansPerSecond;
    private final double maxAngularAccelerationRadiansPerSecondSquared;
    private final double translationKp;
    private final double headingKp;
    private final double positionToleranceMeters;
    private final double headingToleranceRadians;
    private final double slowdownDistanceMeters;
    private final double timeoutMultiplier;

    private PathSequence path;
    private PathEventScheduler eventScheduler = new PathEventScheduler(null);
    private PathEventListener eventListener;
    private ChassisSpeeds command = new ChassisSpeeds();
    private PathSample closestSample;
    private double elapsedSeconds;
    private boolean busy;
    private boolean finished;
    private boolean timedOut;
    private boolean holdEnd;
    private boolean holdingEnd;

    public OwnSwerveFollowerBackend() {
        this(
                DEFAULT_MAX_VELOCITY,
                DEFAULT_MAX_ACCELERATION,
                DEFAULT_MAX_ANGULAR_VELOCITY,
                DEFAULT_MAX_ANGULAR_ACCELERATION,
                DEFAULT_TRANSLATION_KP,
                DEFAULT_HEADING_KP,
                DEFAULT_POSITION_TOLERANCE,
                DEFAULT_HEADING_TOLERANCE,
                DEFAULT_SLOWDOWN_DISTANCE,
                DEFAULT_TIMEOUT_MULTIPLIER);
    }

    public OwnSwerveFollowerBackend(double maxVelocityMetersPerSecond,
                                    double maxAccelerationMetersPerSecondSquared,
                                    double maxAngularVelocityRadiansPerSecond,
                                    double maxAngularAccelerationRadiansPerSecondSquared,
                                    double translationKp,
                                    double headingKp,
                                    double positionToleranceMeters,
                                    double headingToleranceRadians,
                                    double slowdownDistanceMeters,
                                    double timeoutMultiplier) {
        this.maxVelocityMetersPerSecond = positive(maxVelocityMetersPerSecond, "max velocity");
        this.maxAccelerationMetersPerSecondSquared = positive(
                maxAccelerationMetersPerSecondSquared, "max acceleration");
        this.maxAngularVelocityRadiansPerSecond = positive(
                maxAngularVelocityRadiansPerSecond, "max angular velocity");
        this.maxAngularAccelerationRadiansPerSecondSquared = positive(
                maxAngularAccelerationRadiansPerSecondSquared, "max angular acceleration");
        this.translationKp = positive(translationKp, "translation Kp");
        this.headingKp = positive(headingKp, "heading Kp");
        this.positionToleranceMeters = positive(positionToleranceMeters, "position tolerance");
        this.headingToleranceRadians = positive(headingToleranceRadians, "heading tolerance");
        this.slowdownDistanceMeters = positive(slowdownDistanceMeters, "slowdown distance");
        this.timeoutMultiplier = positive(timeoutMultiplier, "timeout multiplier");
    }

    @Override
    public void follow(PathSequence newPath) {
        if (newPath == null || newPath.isEmpty()) {
            throw new IllegalArgumentException("Follower requires a non-empty path");
        }
        path = newPath;
        eventScheduler = new PathEventScheduler(newPath.getEvents());
        eventScheduler.reset();
        command = new ChassisSpeeds();
        closestSample = null;
        elapsedSeconds = 0.0;
        busy = true;
        finished = false;
        timedOut = false;
        holdingEnd = false;
    }

    @Override
    public void update(Pose2d pose, Pose2d velocity, double dtSeconds) {
        if (!busy || path == null) {
            command = new ChassisSpeeds();
            return;
        }
        if (pose == null || !pose.isFinite()) {
            stopAsTimedOut();
            return;
        }

        double dt = SwerveMath.clamp(
                Double.isFinite(dtSeconds) ? dtSeconds : 0.02, 0.001, 0.10);
        elapsedSeconds += dt;
        double nominalTime = Math.max(
                1.0, path.getTotalLengthMeters() / maxVelocityMetersPerSecond);
        if (!holdingEnd && elapsedSeconds > nominalTime * timeoutMultiplier + 1.0) {
            stopAsTimedOut();
            return;
        }

        closestSample = path.closestSample(pose);
        eventScheduler.update(closestSample.distanceAlongPath, eventListener);
        Pose2d endPose = path.getEndPose();

        if (holdingEnd) {
            command = limitAcceleration(holdCommand(endPose, pose), dt);
            return;
        }

        double remaining = Math.max(0.0,
                path.getTotalLengthMeters() - closestSample.distanceAlongPath);
        double positionError = pose.distanceTo(endPose);
        double headingError = SwerveMath.angleDifferenceRad(
                endPose.getHeading(), pose.getHeading());
        if (positionError <= positionToleranceMeters
                && Math.abs(headingError) <= headingToleranceRadians
                && isSlow(velocity)) {
            finished = true;
            if (holdEnd) {
                holdingEnd = true;
                command = limitAcceleration(holdCommand(endPose, pose), dt);
            } else {
                busy = false;
                command = new ChassisSpeeds();
            }
            return;
        }

        double segmentMax = Math.min(maxVelocityMetersPerSecond,
                closestSample.maxVelocityMetersPerSecond);
        double slowdownScale = SwerveMath.clamp(
                remaining / slowdownDistanceMeters, 0.0, 1.0);
        double targetSpeed = Math.max(
                closestSample.endVelocityMetersPerSecond,
                segmentMax * slowdownScale);
        if (remaining <= positionToleranceMeters) {
            targetSpeed = 0.0;
        }

        // Field-frame feed-forward plus field-frame position correction.
        double fieldVx = closestSample.tangentX * targetSpeed
                + translationKp * (closestSample.pose.getX() - pose.getX());
        double fieldVy = closestSample.tangentY * targetSpeed
                + translationKp * (closestSample.pose.getY() - pose.getY());
        double translationMagnitude = Math.hypot(fieldVx, fieldVy);
        if (translationMagnitude > segmentMax && translationMagnitude > 1.0e-9) {
            fieldVx = fieldVx / translationMagnitude * segmentMax;
            fieldVy = fieldVy / translationMagnitude * segmentMax;
        }

        double omega = SwerveMath.clamp(
                headingKp * SwerveMath.angleDifferenceRad(
                        closestSample.pose.getHeading(), pose.getHeading()),
                -maxAngularVelocityRadiansPerSecond,
                maxAngularVelocityRadiansPerSecond);
        ChassisSpeeds target = ChassisSpeeds.fromFieldRelativeSpeeds(
                fieldVx, fieldVy, omega, Rotation2d.fromRadians(pose.getHeading()));
        command = limitAcceleration(target, dt);
    }

    @Override
    public ChassisSpeeds getRobotRelativeCommand() {
        return command;
    }

    @Override
    public boolean isBusy() {
        return busy;
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public boolean isTimedOut() {
        return timedOut;
    }

    @Override
    public double getProgress() {
        if (path == null || path.isEmpty() || closestSample == null) {
            return 0.0;
        }
        double total = path.getTotalLengthMeters();
        return total < 1.0e-9
                ? 1.0
                : SwerveMath.clamp(closestSample.distanceAlongPath / total, 0.0, 1.0);
    }

    public PathSample getClosestSample() {
        return closestSample;
    }

    public void setEventListener(PathEventListener eventListener) {
        this.eventListener = eventListener;
    }

    @Override
    public void setHoldEnd(boolean holdEnd) {
        this.holdEnd = holdEnd;
    }

    @Override
    public boolean isHoldingEnd() {
        return holdingEnd;
    }

    @Override
    public void stop() {
        busy = false;
        holdingEnd = false;
        command = new ChassisSpeeds();
    }

    private ChassisSpeeds holdCommand(Pose2d targetPose, Pose2d currentPose) {
        double fieldVx = translationKp * (targetPose.getX() - currentPose.getX());
        double fieldVy = translationKp * (targetPose.getY() - currentPose.getY());
        double translationMagnitude = Math.hypot(fieldVx, fieldVy);
        if (translationMagnitude > maxVelocityMetersPerSecond
                && translationMagnitude > 1.0e-9) {
            fieldVx = fieldVx / translationMagnitude * maxVelocityMetersPerSecond;
            fieldVy = fieldVy / translationMagnitude * maxVelocityMetersPerSecond;
        }
        double omega = SwerveMath.clamp(
                headingKp * SwerveMath.angleDifferenceRad(
                        targetPose.getHeading(), currentPose.getHeading()),
                -maxAngularVelocityRadiansPerSecond,
                maxAngularVelocityRadiansPerSecond);
        return ChassisSpeeds.fromFieldRelativeSpeeds(
                fieldVx,
                fieldVy,
                omega,
                Rotation2d.fromRadians(currentPose.getHeading()));
    }

    private ChassisSpeeds limitAcceleration(ChassisSpeeds target, double dt) {
        double maxDelta = maxAccelerationMetersPerSecondSquared * dt;
        double maxAngularDelta = maxAngularAccelerationRadiansPerSecondSquared * dt;
        return new ChassisSpeeds(
                approach(command.vxMetersPerSecond, target.vxMetersPerSecond, maxDelta),
                approach(command.vyMetersPerSecond, target.vyMetersPerSecond, maxDelta),
                approach(command.omegaRadiansPerSecond, target.omegaRadiansPerSecond,
                        maxAngularDelta));
    }

    private void stopAsTimedOut() {
        busy = false;
        holdingEnd = false;
        timedOut = true;
        command = new ChassisSpeeds();
    }

    private boolean isSlow(Pose2d velocity) {
        if (velocity == null || !velocity.isFinite()) {
            return true;
        }
        return Math.hypot(velocity.getX(), velocity.getY()) < 0.08
                && Math.abs(velocity.getHeading()) < 0.15;
    }

    private static double approach(double current, double target, double maxDelta) {
        double delta = target - current;
        return current + SwerveMath.clamp(delta, -maxDelta, maxDelta);
    }

    private static double positive(double value, String label) {
        if (!Double.isFinite(value) || value <= 0.0) {
            throw new IllegalArgumentException(label + " must be positive and finite");
        }
        return value;
    }
}
