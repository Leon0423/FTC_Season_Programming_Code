package org.firstinspires.ftc.teamcode.swerve.dashboard;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;

public class SwerveDashboardTelemetry {
    private final PanelsTelemetryBridge panels = new PanelsTelemetryBridge();

    public void send(Telemetry telemetry, SwerveSubsystem swerve, double loopMs,
                     double xCommand, double yCommand, double rotCommand) {
        // ===== 整車層級 telemetry =====
        // 整車層級：先看 loop 是否穩、駕駛命令是否如預期、IMU heading 是否正確。
        panels.graph("loop.ms", loopMs);
        panels.graph("loop.hz", loopMs > 0.0 ? 1000.0 / loopMs : 0.0);
        panels.graph("drive.cmd.xMps", xCommand);
        panels.graph("drive.cmd.yMps", yCommand);
        panels.graph("drive.cmd.rotRad", rotCommand);
        // 有些 OpMode（例如 AutoTunePID、Pinpoint 自動）會關閉 Control Hub IMU，這時不畫 heading。
        if (swerve.isControlHubImuEnabled()) {
            panels.graph("imu.headingDeg", swerve.getHeading());
        }

        // ===== Module telemetry，順序維持 FL、FR、BL、BR =====
        sendModule("FL", swerve.getFrontLeft());
        sendModule("FR", swerve.getFrontRight());
        sendModule("BL", swerve.getBackLeft());
        sendModule("BR", swerve.getBackRight());
        panels.update(telemetry);
    }

    public boolean isAvailable() {
        return panels.isAvailable();
    }

    private void sendModule(String prefix, SwerveModule module) {
        // ===== Turning telemetry =====
        // 單顆 module 層級：調 PID 時最常看 current/target/error/output 這四條曲線。
        panels.graph(prefix + ".angle.currentDeg", Math.toDegrees(module.getCurrentAngleRad()));
        panels.graph(prefix + ".angle.targetDeg", Math.toDegrees(module.getTargetAngleRad()));
        panels.graph(prefix + ".turn.errorDeg", Math.toDegrees(module.getTurningErrorRad()));
        panels.graph(prefix + ".turn.output", module.getTurningOutput());

        // ===== Drive / encoder telemetry =====
        // drive 與 encoder 數值用來分辨「輪角控制問題」還是「驅動馬達/編碼器問題」。
        panels.graph(prefix + ".drive.output", module.getDriveOutput());
        panels.graph(prefix + ".drive.targetMps", module.getTargetSpeedMps());
        panels.graph(prefix + ".drive.velocityMps", module.getDriveVelocityMetersPerSecond());
        panels.graph(prefix + ".encoder.voltage", module.getLastVoltage());

        // ===== Fault state telemetry =====
        // state 以 ordinal 顯示：0=WAITING, 1=OK, 2=FAULT。
        panels.graph(prefix + ".samples.invalid", module.getInvalidSampleCount());
        panels.graph(prefix + ".state", module.getModuleState().ordinal());
    }
}
