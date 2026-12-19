package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.config.PodConfig;

/**
 * 測試 1：轉向伺服方向 + 絕對編碼器電壓範圍（支援手把 + FTC 工具箱 Panels 遠端控制）
 * 支援 1 ~ 4 顆模組獨立偵測：未在 Robot Configuration 找到的模組不會讓程式當機，並回報缺少的硬體名稱。
 */
@Configurable
@TeleOp(name = "Test_1_ServoDirection_Voltage", group = "Swerve Test")
public class _1_ServoDirectionVoltageTest extends LinearOpMode {
    private static final double kTestPower = 0.3;
    private static final double kFeedbackDecideVolts = 0.5;
    private static final double kWrapJumpVolts = ModuleConstants.kAnalogInputMaxVolts / 2.0;
    private static final String[] kKeys = {"fl", "fr", "bl", "br"};

    // Panels 遠端控制欄位
    public static int podIndex = TestUtil.kAllIndex; // 0=FL, 1=FR, 2=BL, 3=BR, 4=ALL
    public static double remotePower = 0.0;          // -1 ~ 1（RB/LB 未按時生效）
    public static boolean resetTrigger = false;

    private final PodConfig[] pods = DriveConstants.kAllPods;
    private final String[] podNames = new String[4];
    private final CRServo[] servos = new CRServo[4];
    private final AnalogInput[] encoders = new AnalogInput[4];
    private final boolean[] podOk = new boolean[4];
    private final String[] podErr = new String[4];

    private final double[] minVolts = new double[4];
    private final double[] maxVolts = new double[4];
    private final double[] lastVolts = new double[4];
    private final double[] feedbackSumVolts = new double[4];

    private TelemetryManager telemetryM;
    private double commandPower = 0.0;
    private boolean lastLeft = false;
    private boolean lastRight = false;
    private boolean lastY = false;

    @Override
    public void runOpMode() {
        TestUtil.enableBulkRead(hardwareMap);
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        podIndex = TestUtil.kAllIndex;
        remotePower = 0.0;
        resetTrigger = false;

        for (int i = 0; i < 4; i++) {
            podNames[i] = pods[i].podName;
            podOk[i] = false;
            podErr[i] = "";
            servos[i] = null;
            encoders[i] = null;

            StringBuilder missing = new StringBuilder();
            try {
                servos[i] = hardwareMap.get(CRServo.class, pods[i].turnServoName);
                servos[i].setDirection(pods[i].turnServoReversed
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            } catch (Exception e) {
                missing.append(pods[i].turnServoName);
            }
            try {
                encoders[i] = hardwareMap.get(AnalogInput.class, pods[i].turnEncoderName);
            } catch (Exception e) {
                if (missing.length() > 0) missing.append(", ");
                missing.append(pods[i].turnEncoderName);
            }

            if (servos[i] != null && encoders[i] != null) {
                podOk[i] = true;
            } else {
                podErr[i] = "缺:" + missing;
            }
        }
        resetRecords();

        while (opModeInInit()) {
            if (resetTrigger) {
                resetRecords();
                resetTrigger = false;
            }
            updateSensors();
            showTelemetry();
        }

        // 進入 Active 時重設一次，避免 Init 階段首筆未就緒的讀值殘留影響 min/max
        resetRecords();

        while (opModeIsActive()) {
            handleInputs();
            updateSensors();
            applyPower();
            showTelemetry();
        }
        remotePower = 0.0;
        stopAll();
    }

    private void handleInputs() {
        if (gamepad1.dpad_right && !lastRight) podIndex = TestUtil.cycle(podIndex, +1);
        if (gamepad1.dpad_left && !lastLeft) podIndex = TestUtil.cycle(podIndex, -1);
        podIndex = Range.clip(podIndex, 0, TestUtil.kAllIndex);

        if ((gamepad1.y && !lastY) || resetTrigger) {
            resetRecords();
            resetTrigger = false;
        }

        if (gamepad1.right_bumper) {
            commandPower = kTestPower;
        } else if (gamepad1.left_bumper) {
            commandPower = -kTestPower;
        } else {
            commandPower = Range.clip(remotePower, -1.0, 1.0);
        }

        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;
        lastY = gamepad1.y;
    }

    private void applyPower() {
        for (int i = 0; i < 4; i++) {
            if (servos[i] != null) {
                servos[i].setPower(TestUtil.isSelected(podIndex, i) ? commandPower : 0.0);
            }
        }
    }

    private void stopAll() {
        for (CRServo servo : servos) {
            if (servo != null) servo.setPower(0.0);
        }
    }

    private static boolean isValidVoltage(double volts) {
        return Double.isFinite(volts) && volts > 1e-6 && volts <= ModuleConstants.kAnalogInputMaxVolts + 0.15;
    }

    private void updateSensors() {
        for (int i = 0; i < 4; i++) {
            if (encoders[i] == null) {
                lastVolts[i] = 0.0;
                continue;
            }
            double volts = encoders[i].getVoltage();
            if (!isValidVoltage(volts)) {
                continue;
            }
            minVolts[i] = Math.min(minVolts[i], volts);
            maxVolts[i] = Math.max(maxVolts[i], volts);

            double deltaVolts = volts - lastVolts[i];
            boolean powered = servos[i] != null && TestUtil.isSelected(podIndex, i) && commandPower != 0.0;
            if (powered && isValidVoltage(lastVolts[i]) && Math.abs(deltaVolts) < kWrapJumpVolts) {
                double encoderSign = pods[i].absoluteEncoderReversed ? -1.0 : 1.0;
                feedbackSumVolts[i] += deltaVolts * encoderSign * Math.signum(commandPower);
            }
            lastVolts[i] = volts;
        }
    }

    private void resetRecords() {
        for (int i = 0; i < 4; i++) {
            minVolts[i] = Double.POSITIVE_INFINITY;
            maxVolts[i] = Double.NEGATIVE_INFINITY;
            feedbackSumVolts[i] = 0.0;
            if (encoders[i] != null) {
                double v = encoders[i].getVoltage();
                if (isValidVoltage(v)) {
                    minVolts[i] = v;
                    maxVolts[i] = v;
                    lastVolts[i] = v;
                } else {
                    lastVolts[i] = 0.0;
                }
            } else {
                lastVolts[i] = 0.0;
            }
        }
    }

    private String feedbackCode(int i) {
        if (!podOk[i]) return "MISSING";
        if (Math.abs(feedbackSumVolts[i]) < kFeedbackDecideVolts) return "WAIT";
        return feedbackSumVolts[i] > 0 ? "OK" : "ERR";
    }

    private void showTelemetry() {
        telemetryM.addData("selectedPod", podIndex);
        telemetryM.addData("commandPower", commandPower);
        for (int i = 0; i < 4; i++) {
            boolean measured = encoders[i] != null && Double.isFinite(minVolts[i]) && Double.isFinite(maxVolts[i]) && maxVolts[i] >= minVolts[i];
            String k = kKeys[i];
            telemetryM.addData(k + "_ok", podOk[i]);
            if (!podOk[i]) {
                telemetryM.addData(k + "_err", podErr[i]);
            }
            telemetryM.addData(k + "_v", lastVolts[i]);
            telemetryM.addData(k + "_min", measured ? minVolts[i] : "--");
            telemetryM.addData(k + "_max", measured ? maxVolts[i] : "--");
            telemetryM.addData(k + "_fb", feedbackCode(i));
            telemetryM.addData(k + "_rev", pods[i].turnServoReversed);
        }
        telemetryM.update(telemetry);
    }
}
