package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.swerve.dashboard.SwerveDashboardTelemetry;
import org.firstinspires.ftc.teamcode.swerve.localization.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.pathing.OwnSwerveFollowerBackend;
import org.firstinspires.ftc.teamcode.pathing.PathFollowerBackend;
import org.firstinspires.ftc.teamcode.pathing.PathSequence;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;

/**
 * Minimal autonomous example proving the Pinpoint-to-Swerve control loop.
 *
 * <p>The heading/position source is chosen by {@link SwerveSubsystem} from
 * {@code Constants.DriveConstants.kUsePinpoint}.  Path following needs a
 * robot position, so this OpMode only drives when Pinpoint was detected; with
 * the Control Hub IMU (heading only) it reports why and stays still.</p>
 */
@Autonomous(name = "Swerve Pinpoint Path Demo", group = "Swerve")
public class SwervePinpointPathDemo extends LinearOpMode {
    private static final double DEMO_MAX_VELOCITY_MPS = 0.25; // TODO: set after measuring the assembled robot's safe autonomous speed.

    @Override
    public void runOpMode() {
        // 陀螺儀自動判斷：Pinpoint 偵測成功時，localizer 就是 subsystem 內的 Pinpoint，
        // swerve.periodic() 每圈會負責更新它，這裡不要再重複呼叫 update()。
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap);
        PinpointLocalizer localizer = swerve.getPinpointLocalizer();
        SwerveDashboardTelemetry dashboardTelemetry = new SwerveDashboardTelemetry();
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
            addLocalizationTelemetry(swerve, localizer);
            telemetry.addData("Modules ready", swerve.isReadyForCommand());
            dashboardTelemetry.send(telemetry, swerve, 0.0, 0.0, 0.0, 0.0);
            telemetry.update();
            idle();
        }

        if (isStopRequested()) {
            swerve.stopModules();
            return;
        }

        waitForStart();

        if (swerve.getHeadingSource() != SwerveSubsystem.HeadingSource.PINPOINT) {
            // Control Hub IMU 只有角度、沒有位置，無法做路徑追蹤，所以不出力。
            swerve.stopModules();
            while (opModeIsActive()) {
                telemetry.addLine("PATH DISABLED: path following needs Pinpoint position");
                addLocalizationTelemetry(swerve, localizer);
                telemetry.update();
                idle();
            }
            return;
        }

        localizer.resetPose(start);
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        double previousTime = timer.seconds();
        boolean safetyStopped = false;

        while (opModeIsActive() && follower.isBusy()) {
            swerve.periodic();

            double now = timer.seconds();
            double dt = now - previousTime;
            previousTime = now;
            follower.update(localizer.getPose(), localizer.getVelocity(), dt);

            // Pinpoint 失效時 subsystem 可能已切到 IMU；IMU 沒有位置，所以自動階段要停下來。
            if (!swerve.hasPosition() || swerve.hasModuleFault()) {
                follower.stop();
                safetyStopped = true;
                telemetry.addLine("SAFETY STOP: Pinpoint position lost or module fault");
                break;
            }

            ChassisSpeeds command = follower.getRobotRelativeCommand();
            swerve.driveRobotRelative(
                    command.vxMetersPerSecond,
                    command.vyMetersPerSecond,
                    command.omegaRadiansPerSecond);

            addLocalizationTelemetry(swerve, localizer);
            telemetry.addData("Pinpoint Velocity", localizer.getVelocity());
            telemetry.addData("Progress", "%.1f%%", follower.getProgress() * 100.0);
            telemetry.addData("Command", command);
            dashboardTelemetry.send(telemetry, swerve, dt * 1000.0,
                    command.vxMetersPerSecond,
                    command.vyMetersPerSecond,
                    command.omegaRadiansPerSecond);
            telemetry.update();
            idle();
        }

        follower.stop();
        swerve.stopModules();
        addLocalizationTelemetry(swerve, localizer);
        telemetry.addData("Path result", safetyStopped
                ? "SAFETY STOP"
                : (follower.isTimedOut() ? "TIMEOUT" : "COMPLETE"));
        telemetry.update();
    }

    private void addLocalizationTelemetry(SwerveSubsystem swerve, PinpointLocalizer localizer) {
        SwerveSubsystem.HeadingSource source = swerve.getHeadingSource();
        telemetry.addData("Gyro", source.getDisplayName()
                + (swerve.isPinpointFallbackActive() ? " (Pinpoint fallback)" : ""));
        telemetry.addData("Gyro Reason", swerve.getHeadingSourceReason());
        switch (source) {
            case PINPOINT:
                telemetry.addData("Pinpoint Status", "%s / device %s",
                        localizer.getStatus(), localizer.getDeviceStatusName());
                telemetry.addData("Pinpoint Heading deg", "%.1f", swerve.getHeading());
                telemetry.addData("Pinpoint Pose", localizer.getPose());
                break;
            case CONTROL_HUB_IMU:
                telemetry.addData("IMU Heading deg", "%.1f", swerve.getHeading());
                telemetry.addData("Position", "N/A (Control Hub IMU reports heading only)");
                break;
            default:
                telemetry.addData("Heading", "unavailable");
                telemetry.addData("Position", "unavailable");
                break;
        }
    }
}
