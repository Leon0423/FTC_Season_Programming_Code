package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;

@TeleOp(name = "Swerve Auto Set Offset", group = "Swerve Diagnostics")
public class SwerveAutoSetOffset extends LinearOpMode {
    private boolean lastA;
    private boolean lastX;

    @Override
    public void runOpMode() {
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap);
        telemetry.addLine("Point all wheels physically forward, then press A to save offsets.");
        telemetry.addLine("Press X to clear saved offsets and use Constants fallback.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            swerve.periodic();
            if (gamepad1.a && !lastA) {
                swerve.getFrontLeft().saveCurrentPositionAsForward();
                swerve.getFrontRight().saveCurrentPositionAsForward();
                swerve.getBackLeft().saveCurrentPositionAsForward();
                swerve.getBackRight().saveCurrentPositionAsForward();
            }
            if (gamepad1.x && !lastX) {
                swerve.getFrontLeft().clearSavedOffset();
                swerve.getFrontRight().clearSavedOffset();
                swerve.getBackLeft().clearSavedOffset();
                swerve.getBackRight().clearSavedOffset();
            }
            lastA = gamepad1.a;
            lastX = gamepad1.x;

            telemetry.addLine("A: save current physical forward offsets");
            telemetry.addLine("X: clear saved offsets");
            addOffset(swerve.getFrontLeft());
            addOffset(swerve.getFrontRight());
            addOffset(swerve.getBackLeft());
            addOffset(swerve.getBackRight());
            telemetry.update();
        }
        swerve.stopModules();
    }

    private void addOffset(SwerveModule module) {
        telemetry.addData(module.getModuleName(),
                "state %s raw %.1f offset %.1f calibrated %.1f",
                module.getModuleState(),
                Math.toDegrees(module.getRawWheelAngleRad()),
                Math.toDegrees(module.getSavedForwardOffsetRad()),
                Math.toDegrees(module.getCurrentAngleRad()));
    }
}
