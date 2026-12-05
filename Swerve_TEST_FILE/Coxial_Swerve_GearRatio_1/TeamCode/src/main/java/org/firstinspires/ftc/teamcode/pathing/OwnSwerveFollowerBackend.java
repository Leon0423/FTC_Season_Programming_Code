package org.firstinspires.ftc.teamcode.pathing;

import java.util.ArrayList;
import java.util.List;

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

    // How far ahead of the current progress the closest-point search may look.
    // It must cover the distance the robot can travel in one (slow) loop, but
    // stay short enough that a path crossing or returning to itself is never
    // mistaken for its later part.
    private static final double PROGRESS_SEARCH_LOOKAHEAD_METERS = 0.30;
    // Remaining path length at which the follower stops tracking the path and
    // drives directly to the end pose.
    private static final double FINAL_APPROACH_DISTANCE_METERS = 0.05;

    private PathSequence path;
    private PathEventScheduler eventScheduler = new PathEventScheduler(null);
    private PathEventListener eventListener;
    // Robot-frame command sent to the drivetrain.
    private ChassisSpeeds command = new ChassisSpeeds();
    // Field-frame command the acceleration limit is applied to; limiting in
    // the field frame keeps the path straight while the robot rotates.
    private ChassisSpeeds fieldCommand = new ChassisSpeeds();
    private PathSample closestSample;
    private List<PathSegment> segments = new ArrayList<>();
    private double[] segmentEndDistances = new double[0];
    private double finalEndVelocity;
    private double nominalTimeSeconds;
    private double progressDistance;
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
        segments = new ArrayList<>(newPath.getSegments());
        double[] lengths = newPath.getSegmentLengthsMeters();
        segmentEndDistances = new double[lengths.length];
        double cumulative = 0.0;
        double nominal = 0.0;
        for (int i = 0; i < lengths.length; i++) {
            cumulative += lengths[i];
            segmentEndDistances[i] = cumulative;
            // Each segment's own speed limit sets how long it should take, so
            // a deliberately slow segment does not trip the timeout.
            nominal += lengths[i] / effectiveMaxVelocity(segments.get(i));
        }
        nominalTimeSeconds = Math.max(1.0, nominal);
        finalEndVelocity = segments.get(segments.size() - 1).getEndVelocityMetersPerSecond();

        eventScheduler = new PathEventScheduler(newPath.getEvents());
        eventScheduler.reset();
        command = new ChassisSpeeds();
        fieldCommand = new ChassisSpeeds();
        closestSample = null;
        progressDistance = 0.0;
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
            fieldCommand = new ChassisSpeeds();
            return;
        }
        if (pose == null || !pose.isFinite()) {
            stopAsTimedOut();
            return;
        }

        double dt = SwerveMath.clamp(
                Double.isFinite(dtSeconds) ? dtSeconds : 0.02, 0.001, 0.10);
        elapsedSeconds += dt;
        if (!holdingEnd && elapsedSeconds > nominalTimeSeconds * timeoutMultiplier + 1.0) {
            stopAsTimedOut();
            return;
        }

        Pose2d endPose = path.getEndPose();
        if (holdingEnd) {
            applyFieldCommand(holdFieldCommand(endPose, pose), pose, dt);
            return;
        }

        // Search only a short window ahead of the progress already made, so
        // progress never jumps to another part of a looping/crossing path.
        double lookahead = PROGRESS_SEARCH_LOOKAHEAD_METERS
                + 2.0 * maxVelocityMetersPerSecond * dt;
        closestSample = path.closestSampleInWindow(
                pose, progressDistance, progressDistance + lookahead);
        progressDistance = Math.max(progressDistance, closestSample.distanceAlongPath);
        eventScheduler.update(progressDistance, eventListener);

        double remaining = Math.max(0.0, path.getTotalLengthMeters() - progressDistance);
        double positionError = pose.distanceTo(endPose);
        double headingError = SwerveMath.angleDifferenceRad(
                endPose.getHeading(), pose.getHeading());
        boolean passThroughEnd = finalEndVelocity > 1.0e-9;
        if (remaining <= positionToleranceMeters
                && positionError <= positionToleranceMeters
                && Math.abs(headingError) <= headingToleranceRadians
                && (passThroughEnd || isSlow(velocity))) {
            finished = true;
            eventScheduler.fireRemaining(eventListener);
            if (holdEnd) {
                holdingEnd = true;
                applyFieldCommand(holdFieldCommand(endPose, pose), pose, dt);
            } else {
                busy = false;
                command = new ChassisSpeeds();
                fieldCommand = new ChassisSpeeds();
            }
            return;
        }

        // Final approach: once progress reaches the end, steer straight at the
        // end pose (position and heading). Correcting only toward the closest
        // path point would leave the robot parked a few cm short: that point is
        // already under it, while the finish check measures the end pose.
        if (!passThroughEnd && remaining <= FINAL_APPROACH_DISTANCE_METERS) {
            applyFieldCommand(holdFieldCommand(endPose, pose), pose, dt);
            return;
        }

        double segmentMax = Math.min(maxVelocityMetersPerSecond,
                closestSample.maxVelocityMetersPerSecond);
        double targetSpeed = speedLimitAt(progressDistance, segmentMax);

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
        applyFieldCommand(new ChassisSpeeds(fieldVx, fieldVy, omega), pose, dt);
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
                : SwerveMath.clamp(progressDistance / total, 0.0, 1.0);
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
        fieldCommand = new ChassisSpeeds();
    }

    /** Field-frame correction toward the final pose (used while holding the end). */
    private ChassisSpeeds holdFieldCommand(Pose2d targetPose, Pose2d currentPose) {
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
        return new ChassisSpeeds(fieldVx, fieldVy, omega);
    }

    /**
     * Rate-limit a field-frame target, then convert it to the robot frame.
     * The translation limit acts on the velocity vector as a whole, so the
     * direction of travel does not bend while one axis catches up.
     */
    private void applyFieldCommand(ChassisSpeeds fieldTarget, Pose2d pose, double dt) {
        double maxDelta = maxAccelerationMetersPerSecondSquared * dt;
        double dvx = fieldTarget.vxMetersPerSecond - fieldCommand.vxMetersPerSecond;
        double dvy = fieldTarget.vyMetersPerSecond - fieldCommand.vyMetersPerSecond;
        double deltaMagnitude = Math.hypot(dvx, dvy);
        if (deltaMagnitude > maxDelta && deltaMagnitude > 1.0e-9) {
            dvx = dvx / deltaMagnitude * maxDelta;
            dvy = dvy / deltaMagnitude * maxDelta;
        }
        double maxAngularDelta = maxAngularAccelerationRadiansPerSecondSquared * dt;
        fieldCommand = new ChassisSpeeds(
                fieldCommand.vxMetersPerSecond + dvx,
                fieldCommand.vyMetersPerSecond + dvy,
                approach(fieldCommand.omegaRadiansPerSecond,
                        fieldTarget.omegaRadiansPerSecond, maxAngularDelta));
        command = ChassisSpeeds.fromFieldRelativeSpeeds(
                fieldCommand.vxMetersPerSecond,
                fieldCommand.vyMetersPerSecond,
                fieldCommand.omegaRadiansPerSecond,
                Rotation2d.fromRadians(pose.getHeading()));
    }

    /**
     * Speed allowed at a given progress. Each upcoming constraint (an explicit
     * segment end velocity, a slower next segment, or the end of the path)
     * ramps the speed down linearly over the slowdown distance before it.
     */
    private double speedLimitAt(double distanceAlongPath, double currentSegmentMax) {
        double limit = currentSegmentMax;
        int firstIndex = segmentEndDistances.length - 1;
        for (int i = 0; i < segmentEndDistances.length; i++) {
            if (segmentEndDistances[i] >= distanceAlongPath) {
                firstIndex = i;
                break;
            }
        }
        for (int i = firstIndex; i < segmentEndDistances.length; i++) {
            double gap = segmentEndDistances[i] - distanceAlongPath;
            if (gap > slowdownDistanceMeters) {
                break;
            }
            double boundarySpeed;
            if (i == segmentEndDistances.length - 1) {
                boundarySpeed = finalEndVelocity;
            } else {
                boundarySpeed = effectiveMaxVelocity(segments.get(i + 1));
                PathSegment segment = segments.get(i);
                if (segment.hasExplicitEndVelocity()) {
                    boundarySpeed = Math.min(boundarySpeed,
                            segment.getEndVelocityMetersPerSecond());
                }
            }
            if (boundarySpeed < limit) {
                double ramp = SwerveMath.clamp(
                        Math.max(0.0, gap) / slowdownDistanceMeters, 0.0, 1.0);
                limit = Math.min(limit,
                        boundarySpeed + (currentSegmentMax - boundarySpeed) * ramp);
            }
        }
        return Math.max(0.0, limit);
    }

    private double effectiveMaxVelocity(PathSegment segment) {
        return Math.min(maxVelocityMetersPerSecond, segment.getMaxVelocityMetersPerSecond());
    }

    private void stopAsTimedOut() {
        busy = false;
        holdingEnd = false;
        timedOut = true;
        command = new ChassisSpeeds();
        fieldCommand = new ChassisSpeeds();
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
