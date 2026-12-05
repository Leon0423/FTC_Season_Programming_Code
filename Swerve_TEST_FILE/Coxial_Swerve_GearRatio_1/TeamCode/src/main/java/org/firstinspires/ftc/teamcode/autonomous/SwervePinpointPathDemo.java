package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.swerve.localization.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.pathing.OwnSwerveFollowerBackend;
import org.firstinspires.ftc.teamcode.pathing.PathFollowerBackend;
import org.firstinspires.ftc.teamcode.pathing.PathSequence;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;

/** Minimal autonomous example proving the Pinpoint-to-Swerve control loop. */
@Autonomous(name = "Swerve Pinpoint Path Demo", group = "Swerve")
public class SwervePinpointPathDemo extends LinearOpMode {
    private static final double DEMO_MAX_VELOCITY_MPS = 0.25; // TODO: set after measuring the assembled robot's safe autonomous speed.

    @Override
    public void runOpMode() {
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap, false);
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap);
        PathFollowerBackend follower = new OwnSwerveFollowerBackend();

        Pose2d start = new Pose2d(0.0, 0.0, 0.0);
        PathSequence path = new PathSequence()
                .line(start, new Pose2d(0.60, 0.0, 0.0))
                .headingConstant(0.0)
                .maxVelocity(DEMO_MAX_VELOCITY_MPS)
                .bezier(
                        new Pose2d(0.60, 0.0, 0.0),
                        new Pose2d(0.85, 0.0, 0.0),
                        new Pose2d(0.85, 0.45, 0.0),
                        new Pose2d(0.60, 0.45, 0.0))
                .headingLinear(0.0, Math.toRadians(90.0))
                .maxVelocity(DEMO_MAX_VELOCITY_MPS);

        telemetry.addLine("Pinpoint + native Swerve path demo");
        telemetry.addLine("Measure Pinpoint offsets and encoder directions before driving");
        telemetry.update();

        while (!isStarted() && !isStopRequested()) {
            swerve.periodic();
            swerve.alignAllModulesToZero();
            localizer.update();
            telemetry.addData("Pinpoint", localizer.getStatus());
            telemetry.addData("Pose", localizer.getPose());
            telemetry.addData("Modules ready", swerve.isReadyForCommand());
            telemetry.update();
            idle();
        }

        if (isStopRequested()) {
            swerve.stopModules();
            return;
        }

        waitForStart();
        localizer.resetPose(start);
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        double previousTime = timer.seconds();
        boolean safetyStopped = false;

        while (opModeIsActive() && follower.isBusy()) {
            localizer.update();
            swerve.periodic();

            double now = timer.seconds();
            double dt = now - previousTime;
            previousTime = now;
            follower.update(localizer.getPose(), localizer.getVelocity(), dt);

            if (!localizer.isHealthy() || swerve.hasModuleFault()) {
                follower.stop();
                safetyStopped = true;
                telemetry.addLine("SAFETY STOP: localization or module fault");
                break;
            }

            ChassisSpeeds command = follower.getRobotRelativeCommand();
            swerve.driveRobotRelative(
                    command.vxMetersPerSecond,
                    command.vyMetersPerSecond,
                    command.omegaRadiansPerSecond);

            telemetry.addData("Pose", localizer.getPose());
            telemetry.addData("Velocity", localizer.getVelocity());
            telemetry.addData("Progress", "%.1f%%", follower.getProgress() * 100.0);
            telemetry.addData("Command", command);
            telemetry.update();
            idle();
        }

        follower.stop();
        swerve.stopModules();
        telemetry.addData("Path result", safetyStopped
                ? "SAFETY STOP"
                : (follower.isTimedOut() ? "TIMEOUT" : "COMPLETE"));
        telemetry.update();
    }
}
