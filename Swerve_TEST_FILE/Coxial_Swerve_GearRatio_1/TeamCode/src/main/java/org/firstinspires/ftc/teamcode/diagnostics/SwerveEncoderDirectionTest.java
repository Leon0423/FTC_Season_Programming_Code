package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveMath;

@TeleOp(name = "Swerve Encoder Direction Test", group = "Swerve Diagnostics")
public class SwerveEncoderDirectionTest extends LinearOpMode {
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
        // 用途：檢查每顆 analog encoder 的方向是否需要 reverse。
        // 這個測試不讓馬達/servo 出力；請用手轉 module 觀察角度增加或減少。
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap, false);
        telemetry.addLine("Hand-turn one module at a time.");
        telemetry.addLine("Convention: CCW from top should increase delta. If opposite, flip AnalogReversed.");
        telemetry.update();
        waitForStart();
        // Establish the first accepted sample before taking the delta origin.
        swerve.periodic();
        captureStarts(swerve);

        while (opModeIsActive()) {
            swerve.periodic();
            swerve.stopModules();

            if (gamepad1.a && !lastA) {
                captureStarts(swerve);
            }
            lastA = gamepad1.a;

            double flCurrent = swerve.getFrontLeft().readRawWheelAngleForDiagnostic();
            double frCurrent = swerve.getFrontRight().readRawWheelAngleForDiagnostic();
            double blCurrent = swerve.getBackLeft().readRawWheelAngleForDiagnostic();
            double brCurrent = swerve.getBackRight().readRawWheelAngleForDiagnostic();
            flAccum += updateDelta(flCurrent, flLast);
            frAccum += updateDelta(frCurrent, frLast);
            blAccum += updateDelta(blCurrent, blLast);
            brAccum += updateDelta(brCurrent, brLast);
            flLast = flCurrent;
            frLast = frCurrent;
            blLast = blCurrent;
            brLast = brCurrent;

            telemetry.addLine("A: reset deltas");
            telemetry.addLine("Turn viewed from top: CCW should be positive, CW should be negative.");
            telemetry.addLine("If a module is opposite, change its k...AnalogReversed in Constants.");
            addDelta("FL", flAccum);
            addDelta("FR", frAccum);
            addDelta("BL", blAccum);
            addDelta("BR", brAccum);
            telemetry.update();
            idle();
        }

        swerve.stopModules();
    }

    private void captureStarts(SwerveSubsystem swerve) {
        flLast = swerve.getFrontLeft().readRawWheelAngleForDiagnostic();
        frLast = swerve.getFrontRight().readRawWheelAngleForDiagnostic();
        blLast = swerve.getBackLeft().readRawWheelAngleForDiagnostic();
        brLast = swerve.getBackRight().readRawWheelAngleForDiagnostic();
        flAccum = 0.0;
        frAccum = 0.0;
        blAccum = 0.0;
        brAccum = 0.0;
    }

    private double updateDelta(double currentAngle, double lastAngle) {
        return SwerveMath.angleDifferenceRad(currentAngle, lastAngle);
    }

    private void addDelta(String name, double accumulatedRad) {
        telemetry.addData(name, "delta %.1f deg", Math.toDegrees(accumulatedRad));
    }
}
