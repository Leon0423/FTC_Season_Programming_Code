package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.swerve.localization.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;

/** Stationary/push test for Pinpoint configuration before autonomous testing. */
@TeleOp(name = "_6_Pinpoint Localization Test", group = "Swerve Diagnostics")
public class _6_PinpointLocalizationTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap);
        boolean lastA = false;
        waitForStart();

        while (opModeIsActive()) {
            localizer.update();
            if (gamepad1.aWasPressed()) {
                localizer.resetPose(new Pose2d());
            }

            telemetry.addLine("A: reset pose to (0, 0, 0)");
            telemetry.addData("Status", localizer.getStatus());
            telemetry.addData("Pose", localizer.getPose());
            telemetry.addData("Velocity", localizer.getVelocity());
            telemetry.update();
            idle();
        }
    }
}
