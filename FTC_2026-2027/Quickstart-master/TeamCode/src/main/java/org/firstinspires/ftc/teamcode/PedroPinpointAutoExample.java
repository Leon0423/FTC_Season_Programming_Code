package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

/**
 * Minimal Pedro Pathing 3.x autonomous example for a mecanum drive with goBILDA Pinpoint.
 * Tune the Pinpoint offsets, motor directions, and Foresight values on the actual robot.
 */
@Autonomous(name = "Example: Pedro + Pinpoint", group = "Examples")
public class PedroPinpointAutoExample extends LinearOpMode {

    // These names match the drive motors and Pinpoint in the current project examples.
    private static final String FRONT_LEFT = "frontLeft";
    private static final String FRONT_RIGHT = "frontRight";
    private static final String BACK_LEFT = "backLeft";
    private static final String BACK_RIGHT = "backRight";
    private static final String PINPOINT = "pinpoint";

    // Field positions are in inches; heading is in radians. Replace with your actual start/route.
    private static final Pose START = new Pose(12, 12, 0);
    private Follower follower;

    @Override
    public void runOpMode() throws InterruptedException {
        follower = createFollower();
        follower.setPose(START);

        Path firstLeg = curve(
                START,
                new Pose(28, 12),
                new Pose(38, 28),
                new Pose(48, 28)
        ).constant(0);
        Path parkLeg = line(
                new Pose(48, 28, 0),
                new Pose(60, 36, Math.PI / 2)
        ).linear(0, Math.PI / 2);

        telemetry.addLine("Ready: Pedro Pathing + Pinpoint");
        telemetry.addData("Starting pose", "(%.1f, %.1f, %.1f deg)",
                START.x(), START.y(), Math.toDegrees(START.heading()));
        telemetry.addLine("Check the robot is on blocks / wheels clear before first motion test.");
        telemetry.update();
        waitForStart();

        if (isStopRequested()) {
            follower.stop();
            return;
        }

        follower.setPose(START);
        follower.update();
        followWhileActive(firstLeg, "Outbound");
        if (opModeIsActive()) {
            followWhileActive(parkLeg, "Park");
        }

        follower.stop();
        telemetry.addLine("Autonomous path finished.");
        telemetry.update();
    }

    private void followWhileActive(Path path, String label) {
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            Pose pose = follower.pose();
            telemetry.addData("Leg", label);
            telemetry.addData("Pose", "x %.1f in, y %.1f in, h %.1f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Path completion", "%.0f%%", follower.completion() * 100.0);
            telemetry.update();
        }
    }

    private Follower createFollower() {
        MecanumConfig driveConfig = new MecanumConfig(c -> {
            c.frontLeftName.set(FRONT_LEFT);
            c.frontRightName.set(FRONT_RIGHT);
            c.backLeftName.set(BACK_LEFT);
            c.backRightName.set(BACK_RIGHT);

            // Matches this project's TeleOp example: right side reversed.
            // Verify wheel rotation on blocks before driving on the floor.
            c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
            c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
            c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
            c.manualBrakeMode.set(true);
        });

        PinpointConfig localizerConfig = new PinpointConfig(c -> {
            c.name.set(PINPOINT);
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            // Placeholder offsets: replace with values measured by the Pinpoint tuner.
            c.xPodOffset.set(0.0);
            c.yPodOffset.set(0.0);
            c.offsetUnits.set(DistanceUnit.INCH);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
        });

        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, driveConfig),
                createExampleForesight()
        );
    }

    /**
     * Conservative starter controller values, not calibrated robot constants.
     * Run the Pedro Foresight and Pinpoint tuners and replace these values before competition.
     */
    private Foresight createExampleForesight() {
        ForesightConfig config = new ForesightConfig(c -> {
            c.headingFeedback.set(Controller.proportional(0.08));
            c.forwardTranslational.set(Controller.proportional(0.08));
            c.strafeTranslational.set(Controller.proportional(0.08));
            c.brake.set(Controller.proportionalFeedforward(0.01));
            c.coast.set(Controller.proportionalFeedforward(0.0));

            c.linearBrakeCoefficients.set(Matrix.diag(0.002, 0.002));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0001, 0.0001));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.01, 0.001));

            // Starting estimates in inches/second. Tune these for this exact robot.
            c.maxAchievableForwardVelocity.set(30.0);
            c.maxAchievableStrafeVelocity.set(24.0);
            c.naturalForwardDeceleration.set(24.0);
            c.naturalStrafeDeceleration.set(20.0);
        });
        return new Foresight(config);
    }
}
