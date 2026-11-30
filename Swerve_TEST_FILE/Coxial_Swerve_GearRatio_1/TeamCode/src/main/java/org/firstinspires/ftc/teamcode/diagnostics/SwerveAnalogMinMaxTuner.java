package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveMath;

@TeleOp(name = "Swerve Analog Min Max Tuner", group = "Swerve Diagnostics")
public class SwerveAnalogMinMaxTuner extends LinearOpMode {
    private static final String[] MODULE_NAMES = {"FL", "FR", "BL", "BR"};
    private static final String[] ENCODER_NAMES = {
            DriveConstants.kFrontLeftAbsoluteEncoderName,
            DriveConstants.kFrontRightAbsoluteEncoderName,
            DriveConstants.kBackLeftAbsoluteEncoderName,
            DriveConstants.kBackRightAbsoluteEncoderName
    };
    private static final String[] SERVO_NAMES = {
            DriveConstants.kFrontLeftTurningServoName,
            DriveConstants.kFrontRightTurningServoName,
            DriveConstants.kBackLeftTurningServoName,
            DriveConstants.kBackRightTurningServoName
    };
    private static final double[] CONFIGURED_MIN_VOLTS = {
            DriveConstants.kFrontLeftAnalogMinVolts,
            DriveConstants.kFrontRightAnalogMinVolts,
            DriveConstants.kBackLeftAnalogMinVolts,
            DriveConstants.kBackRightAnalogMinVolts
    };
    private static final double[] CONFIGURED_MAX_VOLTS = {
            DriveConstants.kFrontLeftAnalogMaxVolts,
            DriveConstants.kFrontRightAnalogMaxVolts,
            DriveConstants.kBackLeftAnalogMaxVolts,
            DriveConstants.kBackRightAnalogMaxVolts
    };

    private final double[] minVolts = new double[MODULE_NAMES.length];
    private final double[] maxVolts = new double[MODULE_NAMES.length];
    private final double[] lastVolts = new double[MODULE_NAMES.length];
    private final int[] invalidSamples = new int[MODULE_NAMES.length];
    private boolean lastA;

    @Override
    public void runOpMode() {
        // 參考 Pedro Pathing 的 Analog Min / Max Tuner。
        // 用途：實測每顆 Axon analog encoder 的最低/最高電壓，確認是否真的接近 0~3.3V。
        AnalogInput[] encoders = new AnalogInput[MODULE_NAMES.length];
        CRServo[] servos = new CRServo[MODULE_NAMES.length];
        for (int i = 0; i < MODULE_NAMES.length; i++) {
            encoders[i] = hardwareMap.get(AnalogInput.class, ENCODER_NAMES[i]);
            servos[i] = hardwareMap.get(CRServo.class, SERVO_NAMES[i]);
            servos[i].setPower(0.0);
        }

        resetMinMax();
        telemetry.addLine("Rotate each module by hand 4-5 full steering revolutions.");
        telemetry.addLine("A: reset captured min/max. No motor/servo movement is commanded.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a && !lastA) {
                resetMinMax();
            }
            lastA = gamepad1.a;

            for (int i = 0; i < MODULE_NAMES.length; i++) {
                // 持續送 CRServo 中立訊號，避免 servo 控制端浮著；實際供電仍取決於硬體接線。
                servos[i].setPower(0.0);

                double voltage;
                try {
                    voltage = encoders[i].getVoltage();
                } catch (RuntimeException e) {
                    invalidSamples[i]++;
                    continue;
                }
                lastVolts[i] = voltage;
                if (!Double.isFinite(voltage)
                        || voltage < 0.0
                        || voltage > ModuleConstants.kAnalogEncoderRangeVolts) {
                    // A disconnected/noisy sample must not poison the
                    // captured min/max with NaN or an impossible voltage.
                    invalidSamples[i]++;
                    continue;
                }
                minVolts[i] = Math.min(minVolts[i], voltage);
                maxVolts[i] = Math.max(maxVolts[i], voltage);
            }

            telemetry.addLine("A: reset min/max");
            telemetry.addLine("Rotate each encoder several turns, then copy each captured min/max to Constants.");
            telemetry.addLine("If range is tiny or stuck, check power/signal wiring first.");
            for (int i = 0; i < MODULE_NAMES.length; i++) {
                double span = maxVolts[i] - minVolts[i];
                double configuredSpan = CONFIGURED_MAX_VOLTS[i] - CONFIGURED_MIN_VOLTS[i];
                boolean configuredRangeValid = Double.isFinite(configuredSpan)
                        && configuredSpan > 0.0;
                double rawDeg = configuredRangeValid
                        ? Math.toDegrees(SwerveMath.normalizeRadiansZeroToTwoPi(
                                (lastVolts[i] - CONFIGURED_MIN_VOLTS[i]) / configuredSpan
                                        * 2.0 * Math.PI))
                        : Double.NaN;
                telemetry.addData(MODULE_NAMES[i],
                        "now %.3fV captured %.3f..%.3f (%.3fV) configured %.3f..%.3f raw %.1fdeg invalid %d",
                        lastVolts[i], minVolts[i], maxVolts[i], span,
                        CONFIGURED_MIN_VOLTS[i], CONFIGURED_MAX_VOLTS[i], rawDeg,
                        invalidSamples[i]);
            }
            telemetry.update();
            idle();
        }

        for (CRServo servo : servos) {
            servo.setPower(0.0);
        }
    }

    private void resetMinMax() {
        for (int i = 0; i < MODULE_NAMES.length; i++) {
            minVolts[i] = Double.POSITIVE_INFINITY;
            maxVolts[i] = Double.NEGATIVE_INFINITY;
            lastVolts[i] = 0.0;
            invalidSamples[i] = 0;
        }
    }
}
