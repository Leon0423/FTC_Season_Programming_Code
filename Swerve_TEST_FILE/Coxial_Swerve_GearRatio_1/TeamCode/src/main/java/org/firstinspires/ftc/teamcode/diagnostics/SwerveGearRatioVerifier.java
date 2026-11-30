package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveMath;

@TeleOp(name = "Swerve Gear Ratio 1 Verifier", group = "Swerve Diagnostics")
public class SwerveGearRatioVerifier extends LinearOpMode {
    // last 是上一圈讀到的 raw wheel angle。
    // accum 是把每圈小角度變化累加起來，才能看到「手轉一整圈」是否接近 360 度。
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
        // 用途：確認 Gear Ratio 1 假設是否真的成立。
        // 手動轉 module 一整圈，如果 delta 不是約 360 度，就代表機構/encoder 比例不是 1:1。
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap, false);
        waitForStart();
        // Establish the first accepted sample before taking the delta origin.
        swerve.periodic();
        captureStarts(swerve);

        while (opModeIsActive()) {
            swerve.periodic();
            if (gamepad1.a && !lastA) {
                // A：重新把目前角度當作 0，方便重新開始測某一顆 module。
                captureStarts(swerve);
            }
            lastA = gamepad1.a;

            // 每圈只加「最短角度差」，這樣跨 0/360 邊界時不會突然跳 360 度。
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
        // 重設四顆 module 的累積角度顯示。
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
        // 用 wrap-aware angle difference，避免 179 度到 -179 度被誤判成 358 度。
        return SwerveMath.angleDifferenceRad(currentAngle, lastAngle);
    }

    private void addDelta(String name, SwerveModule module, double accumulatedDelta) {
        telemetry.addData(name, "raw %.1f delta %.1f deg state %s",
                Math.toDegrees(module.readRawWheelAngleForDiagnostic()),
                Math.toDegrees(accumulatedDelta),
                module.getModuleState());
    }
}
