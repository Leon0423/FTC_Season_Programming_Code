package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.swerve.dashboard.SwerveDashboardTelemetry;
import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;

@TeleOp(name = "_1_Swerve Encoder Reader", group = "Swerve Diagnostics")
public class _1_SwerveEncoderReader extends LinearOpMode {
    @Override
    public void runOpMode() {
        // 用途：只讀取四顆 module 的 absolute encoder 狀態。
        // 這個 OpMode 不應該讓 drive motor 或 turning servo 出力，適合第一步硬體檢查。
        // This diagnostic only reads modules; it must also work when no IMU is
        // configured yet.  The TeleOp is the mode that requires the Control Hub IMU.
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap, false);
        SwerveDashboardTelemetry dashboardTelemetry = new SwerveDashboardTelemetry();
        waitForStart();

        while (opModeIsActive()) {
            // periodic() 會刷新 encoder 電壓、角度、FAULT 狀態。
            swerve.periodic();

            // 這個測試程式不讓任何馬達出力。
            // 但 stopModules() 仍會對 CRServo 送 setPower(0.0) 的中立訊號：
            // servo 不會轉，servo rail/控制訊號也不會是未命令狀態。
            // 注意：absolute encoder 是否有電，主要還是取決於 V+/GND 是否正確接到 Hub 供電。
            swerve.stopModules();

            addModule(swerve.getFrontLeft());
            addModule(swerve.getFrontRight());
            addModule(swerve.getBackLeft());
            addModule(swerve.getBackRight());
            // 同時送到 Panels Graph，方便觀察 voltage/state/invalid samples 是否穩定。
            dashboardTelemetry.send(telemetry, swerve, 0.0, 0.0, 0.0, 0.0);
            telemetry.update();
        }
        swerve.stopModules();
    }

    private void addModule(SwerveModule module) {
        // raw deg：還沒扣 offset 的輪角。
        // calibrated deg：扣掉 forward offset 後的輪角；校正完成後，直走方向應接近 0。
        telemetry.addData(module.getModuleName() + " state", module.getModuleState());
        telemetry.addData(module.getModuleName() + " voltage", "%.3f", module.getLastVoltage());
        telemetry.addData(module.getModuleName() + " raw deg", "%.1f",
                Math.toDegrees(module.getRawWheelAngleRad()));
        telemetry.addData(module.getModuleName() + " offset deg", "%.1f (%s)",
                Math.toDegrees(module.getSavedForwardOffsetRad()),
                module.getOffsetSource());
        telemetry.addData(module.getModuleName() + " calibrated deg", "%.1f",
                Math.toDegrees(module.getCurrentAngleRad()));
        telemetry.addData(module.getModuleName() + " invalid count", module.getInvalidSampleCount());
    }
}
