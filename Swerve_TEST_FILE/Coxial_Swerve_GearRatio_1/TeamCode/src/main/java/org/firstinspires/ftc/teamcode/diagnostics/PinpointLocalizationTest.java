package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.localization.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.swerveutil.Pose2d;

/** Stationary/push test for Pinpoint configuration before autonomous testing. */
@TeleOp(name = "Pinpoint Localization Test", group = "Swerve Diagnostics")
public class PinpointLocalizationTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap);
        boolean lastA = false;
        waitForStart();

        while (opModeIsActive()) {
            localizer.update();
            if (gamepad1.a && !lastA) {
                localizer.resetPose(new Pose2d());
            }
            lastA = gamepad1.a;

            telemetry.addLine("A: reset pose to (0, 0, 0)");
            telemetry.addData("Status", localizer.getStatus());
            telemetry.addData("Pose", localizer.getPose());
            telemetry.addData("Velocity", localizer.getVelocity());
            telemetry.update();
            idle();
        }
    }
}
