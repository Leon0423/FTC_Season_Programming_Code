package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystem.Flywheel;

/**
 * 測試 6：飛輪轉速 PIDF 與目標 RPM 調適
 *
 *   用法：
 *     - 在 Panels 調整 kp / ki / kd / kf / targetRPM
 *     - 或用 gamepad1 dpad ↑/↓（±100 RPM，按住 RT ±500 RPM）、B 停止
 *     - 調完後抄回 Config.flywheelPIDF 與 Flywheel.DIST_TABLE / RPM_TABLE
 */
@Configurable
@TeleOp(name = "Test_6_Flywheel_PIDF", group = "Robot Test")
public class _6_FlywheelPIDFTuner extends OpMode {
    public static double kp = Config.flywheelPIDF.p;
    public static double ki = Config.flywheelPIDF.i;
    public static double kd = Config.flywheelPIDF.d;
    public static double kf = Config.flywheelPIDF.f;
    public static double targetRPM = 0.0;

    private DcMotorEx flywheel;
    private boolean spinning = false;
    private TelemetryManager telemetryM;

    private double lastKp = Double.NaN;
    private double lastKi = Double.NaN;
    private double lastKd = Double.NaN;
    private double lastKf = Double.NaN;

    @Override
    public void init() {
        targetRPM = 0.0; // ! 歸零：static 會留著上次的轉速，按 START 飛輪會突然轉起來
        spinning = false;
        flywheel = hardwareMap.get(DcMotorEx.class, Config.flywheel.name);
        flywheel.setDirection(Config.flywheel.direction);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0);

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        applyPIDFIfChanged();
    }

    @Override
    public void loop() {
        applyPIDFIfChanged();

        double step = (gamepad1.right_trigger > 0.5) ? 500.0 : 100.0;
        if (gamepad1.dpadUpWasPressed()) {
            targetRPM = Math.max(0.0, targetRPM + step);
        }
        if (gamepad1.dpadDownWasPressed()) {
            targetRPM = Math.max(0.0, targetRPM - step);
        }
        if (gamepad1.bWasPressed()) {
            targetRPM = 0.0;
        }

        double ticksPerRev = Math.max(1.0, Flywheel.ENCODER_TICKS_PER_REV);
        if (targetRPM > 0) {
            flywheel.setVelocity(targetRPM / 60.0 * ticksPerRev);
            spinning = true;
        } else if (spinning) {
            Flywheel.coast(flywheel);
            spinning = false;
        }

        double currentRPM = flywheel.getVelocity() / ticksPerRev * 60.0;
        telemetryM.addData("targetRPM", targetRPM);
        telemetryM.addData("currentRPM", currentRPM);
        telemetryM.addData("errorRPM", targetRPM - currentRPM);
        telemetryM.addData("hint", "dpad ↑/↓ 調速 (RT ×5)  B 停止");
        telemetryM.update(telemetry);
    }

    @Override
    public void stop() {
        if (flywheel != null) {
            Flywheel.coast(flywheel);
        }
    }

    private void applyPIDFIfChanged() {
        if (kp != lastKp || ki != lastKi || kd != lastKd || kf != lastKf) {
            flywheel.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(kp, ki, kd, kf)
            );
            lastKp = kp;
            lastKi = ki;
            lastKd = kd;
            lastKf = kf;
        }
    }
}
