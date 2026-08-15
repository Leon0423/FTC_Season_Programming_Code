package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;

@TeleOp(name = "Swerve Encoder Reader", group = "Swerve Diagnostics")
public class SwerveEncoderReader extends LinearOpMode {
    @Override
    public void runOpMode() {
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap);
        waitForStart();

        while (opModeIsActive()) {
            swerve.periodic();
            addModule(swerve.getFrontLeft());
            addModule(swerve.getFrontRight());
            addModule(swerve.getBackLeft());
            addModule(swerve.getBackRight());
            telemetry.update();
        }
        swerve.stopModules();
    }

    private void addModule(SwerveModule module) {
        telemetry.addData(module.getModuleName() + " state", module.getModuleState());
        telemetry.addData(module.getModuleName() + " voltage", "%.3f", module.getLastVoltage());
        telemetry.addData(module.getModuleName() + " raw deg", "%.1f",
                Math.toDegrees(module.getRawWheelAngleRad()));
        telemetry.addData(module.getModuleName() + " offset deg", "%.1f",
                Math.toDegrees(module.getSavedForwardOffsetRad()));
        telemetry.addData(module.getModuleName() + " calibrated deg", "%.1f",
                Math.toDegrees(module.getCurrentAngleRad()));
        telemetry.addData(module.getModuleName() + " invalid count", module.getInvalidSampleCount());
    }
}
