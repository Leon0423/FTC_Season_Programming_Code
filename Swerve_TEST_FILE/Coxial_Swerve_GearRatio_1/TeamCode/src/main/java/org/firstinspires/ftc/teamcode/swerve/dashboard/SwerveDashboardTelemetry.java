package org.firstinspires.ftc.teamcode.swerve.dashboard;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;

import java.util.Locale;

public class SwerveDashboardTelemetry {
    private final PanelsTelemetryBridge panels = new PanelsTelemetryBridge();

    public void send(Telemetry telemetry, SwerveSubsystem swerve, double loopMs,
                     double xCommand, double yCommand, double rotCommand) {
        // ===== 整車層級 telemetry =====
        // 整車層級：先看 loop 是否穩、駕駛命令是否如預期、陀螺儀 heading 是否正確。
        panels.graph("loop.ms", loopMs);
        panels.graph("loop.hz", loopMs > 0.0 ? 1000.0 / loopMs : 0.0);
        panels.graph("drive.cmd.xMps", xCommand);
        panels.graph("drive.cmd.yMps", yCommand);
        panels.graph("drive.cmd.rotRad", rotCommand);
        sendHeadingAndPose(swerve);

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

    private void sendHeadingAndPose(SwerveSubsystem swerve) {
        // ===== 陀螺儀 / 定位 telemetry =====
        // graph key 會跟著目前的來源改變：
        //   Pinpoint -> pinpoint.headingDeg、pinpoint.xM、pinpoint.yM（有位置）
        //   IMU      -> imu.headingDeg（只有角度，沒有位置）
        // heading.source：0 = Pinpoint, 1 = Control Hub IMU, 2 = None。
        SwerveSubsystem.HeadingSource source = swerve.getHeadingSource();
        panels.graph("heading.source", source.ordinal());
        panels.graph("heading.available", swerve.isHeadingAvailable() ? 1.0 : 0.0);
        panels.debug("Gyro: " + source.getDisplayName()
                + (swerve.isPinpointFallbackActive() ? " (Pinpoint fallback)" : ""));
        panels.debug("Gyro reason: " + swerve.getHeadingSourceReason());

        if (source == SwerveSubsystem.HeadingSource.NONE) {
            panels.debug("Heading: unavailable (Robot Mode only)");
            panels.debug("Position: unavailable");
            return;
        }

        double headingDeg = swerve.getHeading();
        String key = source.getTelemetryKey();
        panels.graph(key + ".headingDeg", headingDeg);
        panels.debug(String.format(Locale.US, "%s heading: %.1f deg", source.getDisplayName(), headingDeg));

        Pose2d pose = swerve.getPose();
        if (pose != null) {
            panels.graph(key + ".xM", pose.getX());
            panels.graph(key + ".yM", pose.getY());
            panels.graph(key + ".healthy", swerve.hasPosition() ? 1.0 : 0.0);
            panels.debug(String.format(Locale.US, "Pinpoint position: x %.3f m, y %.3f m", pose.getX(), pose.getY()));
        } else {
            panels.debug("Position: N/A (Control Hub IMU reports heading only)");
        }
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
