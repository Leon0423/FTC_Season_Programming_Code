package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveMath;

@TeleOp(name = "Swerve Gear Ratio 1 Verifier", group = "Swerve Diagnostics")
public class SwerveGearRatioVerifier extends LinearOpMode {
    private double flLast;
    private double frLast;
    private double blLast;
    private double brLast;
    private double flAccum;
    private double frAccum;
    private double blAccum;
    private double brAccum;
    private boolean lastA;

    @Override
    public void runOpMode() {
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap);
        waitForStart();
        captureStarts(swerve);

        while (opModeIsActive()) {
            swerve.periodic();
            if (gamepad1.a && !lastA) {
                captureStarts(swerve);
            }
            lastA = gamepad1.a;

            flAccum += updateDelta(swerve.getFrontLeft(), flLast);
            frAccum += updateDelta(swerve.getFrontRight(), frLast);
            blAccum += updateDelta(swerve.getBackLeft(), blLast);
            brAccum += updateDelta(swerve.getBackRight(), brLast);
            flLast = swerve.getFrontLeft().getRawWheelAngleRad();
            frLast = swerve.getFrontRight().getRawWheelAngleRad();
            blLast = swerve.getBackLeft().getRawWheelAngleRad();
            brLast = swerve.getBackRight().getRawWheelAngleRad();

            telemetry.addLine("Press A to reset displayed deltas.");
            telemetry.addLine("Rotate each module one physical steering revolution by hand.");
            telemetry.addLine("Expected delta: about +/-360 deg. If not, Gear Ratio 1 assumption failed.");
            addDelta("FL", swerve.getFrontLeft(), flAccum);
            addDelta("FR", swerve.getFrontRight(), frAccum);
            addDelta("BL", swerve.getBackLeft(), blAccum);
            addDelta("BR", swerve.getBackRight(), brAccum);
            telemetry.update();
        }
        swerve.stopModules();
    }

    private void captureStarts(SwerveSubsystem swerve) {
        flLast = swerve.getFrontLeft().getRawWheelAngleRad();
        frLast = swerve.getFrontRight().getRawWheelAngleRad();
        blLast = swerve.getBackLeft().getRawWheelAngleRad();
        brLast = swerve.getBackRight().getRawWheelAngleRad();
        flAccum = 0.0;
        frAccum = 0.0;
        blAccum = 0.0;
        brAccum = 0.0;
    }

    private double updateDelta(SwerveModule module, double lastAngle) {
        return SwerveMath.angleDifferenceRad(module.getRawWheelAngleRad(), lastAngle);
    }

    private void addDelta(String name, SwerveModule module, double accumulatedDelta) {
        telemetry.addData(name, "raw %.1f delta %.1f deg state %s",
                Math.toDegrees(module.getRawWheelAngleRad()),
                Math.toDegrees(accumulatedDelta),
                module.getModuleState());
    }
}
