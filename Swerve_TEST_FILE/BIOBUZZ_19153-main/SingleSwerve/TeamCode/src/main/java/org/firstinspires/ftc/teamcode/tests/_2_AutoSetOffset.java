package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.config.PodConfig;

import java.util.Map;

/**
 * 測試 2：自動設定零點 offset + 驅動馬達方向測試（支援手把 + FTC 工具箱 Panels 遠端控制）
 * 支援 1 ~ 4 顆模組獨立偵測：未配置或缺少硬體的模組不會造成當機，並回報精確錯誤原因與 Robot Configuration 現有馬達名稱。
 */
@Configurable
@TeleOp(name = "Test_2_AutoSetOffset", group = "Swerve Test")
public class _2_AutoSetOffset extends LinearOpMode {
    private static final String[] kKeys = {"fl", "fr", "bl", "br"};

    // Panels 遠端控制欄位
    public static boolean saveOffsetTrigger = false;
    public static boolean clearOffsetTrigger = false;
    public static boolean driveTestEnable = false;
    public static double driveTestPower = 0.3;

    private final SwerveModule[] modules = new SwerveModule[4];
    private final String[] podErr = new String[4];
    private final String[] podPort = new String[4];
    private int activeCount = 0;
    private String hwMotorNames = "";
    private TelemetryManager telemetryM;
    private boolean lastA = false;
    private boolean lastX = false;
    private String lastAction = "NONE";

    @Override
    public void runOpMode() {
        TestUtil.enableBulkRead(hardwareMap);
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        saveOffsetTrigger = false;
        clearOffsetTrigger = false;
        driveTestEnable = false;
        activeCount = 0;

        // 收集 Robot Configuration 實際存在的 DcMotor 名稱，方便比對拼字
        StringBuilder motorList = new StringBuilder();
        for (Map.Entry<String, DcMotor> entry : hardwareMap.dcMotor.entrySet()) {
            if (motorList.length() > 0) motorList.append(", ");
            motorList.append(entry.getKey());
        }
        hwMotorNames = motorList.toString();

        for (int i = 0; i < 4; i++) {
            PodConfig cfg = DriveConstants.kAllPods[i];
            podErr[i] = "";
            podPort[i] = "";
            try {
                modules[i] = new SwerveModule(hardwareMap, cfg);
                podPort[i] = hardwareMap.get(AnalogInput.class, cfg.turnEncoderName).getConnectionInfo();
                activeCount++;
            } catch (Exception e) {
                modules[i] = null;
                String msg = (e.getMessage() != null && !e.getMessage().isEmpty())
                        ? e.getMessage()
                        : e.getClass().getSimpleName();
                podErr[i] = msg;
            }
        }

        while (!isStopRequested()) {
            for (SwerveModule m : modules) {
                if (m != null) m.update();
            }
            handleInputs();
            runDriveTest();
            showTelemetry();
        }

        driveTestEnable = false;
        for (SwerveModule m : modules) {
            if (m != null) m.stop();
        }
    }

    private void handleInputs() {
        if ((gamepad1.a && !lastA) || saveOffsetTrigger) {
            saveOffsetTrigger = false;
            int okCount = 0;
            for (SwerveModule m : modules) {
                if (m != null && m.saveCurrentAsOffset()) okCount++;
            }
            lastAction = "SAVED_" + okCount + "_OF_" + activeCount;
        }

        if ((gamepad1.x && !lastX) || clearOffsetTrigger) {
            clearOffsetTrigger = false;
            for (SwerveModule m : modules) {
                if (m != null) m.clearSavedOffset();
            }
            lastAction = "CLEARED";
        }

        lastA = gamepad1.a;
        lastX = gamepad1.x;
    }

    private boolean isDriveTestActive() {
        return opModeIsActive() && (gamepad1.b || driveTestEnable);
    }

    private void runDriveTest() {
        double power = isDriveTestActive() ? Range.clip(driveTestPower, -1.0, 1.0) : 0.0;
        for (SwerveModule m : modules) {
            if (m != null) m.runDriveOnly(power);
        }
    }

    private void showTelemetry() {
        telemetryM.addData("lastAction", lastAction);
        telemetryM.addData("driveActive", isDriveTestActive());
        telemetryM.addData("detectedPods", activeCount);
        telemetryM.addData("hwMotors", hwMotorNames);
        for (int i = 0; i < 4; i++) {
            SwerveModule m = modules[i];
            String k = kKeys[i];
            telemetryM.addData(k + "_ok", m != null);
            if (m == null) {
                telemetryM.addData(k + "_err", podErr[i]);
                telemetryM.addData(k + "_deg", 0.0);
                telemetryM.addData(k + "_raw", 0.0);
                telemetryM.addData(k + "_src", "MISSING");
                telemetryM.addData(k + "_vel", 0.0);
            } else {
                telemetryM.addData(k + "_deg", Math.toDegrees(m.getTurningPosition()));
                telemetryM.addData(k + "_raw", Math.toDegrees(m.getRawAngleRad()));
                telemetryM.addData(k + "_src", m.getOffsetSource().name());
                telemetryM.addData(k + "_health", m.getEncoderHealth().name());
                telemetryM.addData(k + "_v", m.getEncoderVolts());
                telemetryM.addData(k + "_port", podPort[i]);
                telemetryM.addData(k + "_vel", m.getDriveVelocityMetersPerSecond());
            }
            telemetryM.addData(k + "_rev", DriveConstants.kAllPods[i].driveMotorReversed);
        }
        telemetryM.update(telemetry);
    }
}
