package org.firstinspires.ftc.teamcode.Test;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/**
 * Limelight 3A object-detector example using the FTC SDK's detector results.
 * Set the pipeline and detected class name to match the Limelight configuration.
 */
@TeleOp(name = "Example: Limelight detector", group = "Examples")
public class LimelightDetectorExample extends LinearOpMode {

    private static final String LIMELIGHT_NAME = "limelight";
    private static final int PIPELINE_INDEX = 0;
    // Replace this with the exact class label configured in the Limelight model.
    private static final String TARGET_CLASS = "game_element";

    @Override
    public void runOpMode() throws InterruptedException {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        telemetry.setMsTransmissionInterval(50);
        limelight.pipelineSwitch(PIPELINE_INDEX);
        limelight.start();

        telemetry.addLine("Limelight detector ready.");
        telemetry.addData("Pipeline", PIPELINE_INDEX);
        telemetry.addData("Looking for class", TARGET_CLASS);
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                LLResult result = limelight.getLatestResult();
                if (result == null || !result.isValid()) {
                    telemetry.addLine("No valid Limelight result");
                    telemetry.update();
                    continue;
                }

                List<LLResultTypes.DetectorResult> detections = result.getDetectorResults();
                LLResultTypes.DetectorResult bestTarget = null;
                for (LLResultTypes.DetectorResult detection : detections) {
                    telemetry.addData("Detection", "%s | tx %.1f deg | ty %.1f deg | area %.1f%%",
                            detection.getClassName(), detection.getTargetXDegrees(),
                            detection.getTargetYDegrees(), detection.getTargetArea());

                    if (TARGET_CLASS.equals(detection.getClassName())
                            && (bestTarget == null
                            || detection.getTargetArea() > bestTarget.getTargetArea())) {
                        bestTarget = detection;
                    }
                }

                if (bestTarget == null) {
                    telemetry.addData("Selected target", "none (class must equal '%s')", TARGET_CLASS);
                } else {
                    telemetry.addData("Selected target", bestTarget.getClassName());
                    telemetry.addData("Target horizontal angle", "%.2f deg", bestTarget.getTargetXDegrees());
                    telemetry.addData("Target vertical angle", "%.2f deg", bestTarget.getTargetYDegrees());
                    telemetry.addData("Target area", "%.2f%%", bestTarget.getTargetArea());
                }

                telemetry.update();
            }
        } finally {
            limelight.stop();
        }
    }
}
