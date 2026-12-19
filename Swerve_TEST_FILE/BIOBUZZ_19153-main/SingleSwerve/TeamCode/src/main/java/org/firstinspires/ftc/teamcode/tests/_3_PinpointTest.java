package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;

/**
 * 測試 3：Pinpoint（里程計輪方向 + 朝向；支援手把 + FTC 工具箱 Panels 遠端歸零與監控）
 */
@Configurable
@TeleOp(name = "Test_3_Pinpoint", group = "Swerve Test")
public class _3_PinpointTest extends LinearOpMode {
    private static final double kDecideCm = 5.0;

    // Panels 遠端歸零觸發
    public static boolean resetTrigger = false;

    private GoBildaPinpointDriver pinpoint;
    private TelemetryManager telemetryM;
    private boolean lastB = false;

    @Override
    public void runOpMode() {
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        resetTrigger = false;

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, GyroConstants.kPinpointName);
        configurePinpoint();

        while (!isStopRequested()) {
            if ((gamepad1.b && !lastB) || resetTrigger) {
                resetTrigger = false;
                pinpoint.resetPosAndIMU();
            }
            lastB = gamepad1.b;

            pinpoint.update();
            showTelemetry();
        }
    }

    private void configurePinpoint() {
        pinpoint.setEncoderResolution(GyroConstants.kPinpointPodType);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.setOffsets(0.0, 0.0, DistanceUnit.MM);
        pinpoint.resetPosAndIMU();
    }

    private void showTelemetry() {
        double xCm = pinpoint.getPosX(DistanceUnit.CM);
        double yCm = pinpoint.getPosY(DistanceUnit.CM);
        double headingDeg = pinpoint.getHeading(AngleUnit.DEGREES);

        telemetryM.addData("status", pinpoint.getDeviceStatus().name());
        telemetryM.addData("xCm", xCm);
        telemetryM.addData("yCm", yCm);
        telemetryM.addData("headingDeg", headingDeg);
        telemetryM.addData("xDir", directionCode(xCm));
        telemetryM.addData("yDir", directionCode(yCm));
        telemetryM.update(telemetry);
    }

    private static String directionCode(double cm) {
        if (Math.abs(cm) < kDecideCm) return "WAIT";
        return cm > 0 ? "FORWARD" : "REVERSED";
    }
}
