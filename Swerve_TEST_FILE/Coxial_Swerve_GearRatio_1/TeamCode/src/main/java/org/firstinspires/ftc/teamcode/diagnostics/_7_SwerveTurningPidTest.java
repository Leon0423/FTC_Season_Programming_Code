package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.swerve.dashboard.SwerveDashboardTelemetry;
import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;

@TeleOp(name = "_7_Swerve Turning PID Test", group = "Swerve Diagnostics")
public class _7_SwerveTurningPidTest extends LinearOpMode {
    private enum Selection {
        ALL,
        FL,
        FR,
        BL,
        BR
    }

    private Selection selection = Selection.ALL;
    private double targetDeg;
    private boolean lastA;
    private boolean lastB;
    private boolean lastX;
    private boolean lastY;
    private boolean lastLeftBumper;
    private boolean lastRightBumper;
    private boolean lastDpadUp;
    private boolean lastDpadDown;

    @Override
    public void runOpMode() {
        // 參考 Pedro 的 pod PIDF tuning 思路，但不使用 localization/odometry。
        // 這個 OpMode 只測 turning CRServo，drive motor 永遠保持 0。
        // PID tuning does not use heading; do not make this test depend on an
        // IMU configuration that is unrelated to the steering loop.
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap, false);
        SwerveDashboardTelemetry dashboardTelemetry = new SwerveDashboardTelemetry();
        ElapsedTime loopTimer = new ElapsedTime();

        telemetry.addLine("Robot should be lifted. Drive motors stay at 0.");
        telemetry.addLine("A=0deg, B=90deg, X=180deg, Y=-90deg.");
        telemetry.addLine("LB/RB select module, Dpad up/down nudges target by 5deg.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();

            handleButtons();
            // Refresh once before issuing turning commands. Module accessors
            // used by telemetry return this cached sample.
            swerve.periodic();
            commandSelectedModules(swerve);
            swerve.stopDriveMotorsOnly();

            telemetry.addData("Selection", selection);
            telemetry.addData("Target", "%.1f deg", targetDeg);
            telemetry.addLine("Panels: graph target/current/error/output for selected module.");
            addModule(swerve.getFrontLeft());
            addModule(swerve.getFrontRight());
            addModule(swerve.getBackLeft());
            addModule(swerve.getBackRight());
            dashboardTelemetry.send(telemetry, swerve, loopMs, 0.0, 0.0, 0.0);
            telemetry.update();
            idle();
        }

        swerve.stopModules();
    }

    private void handleButtons() {
        if (gamepad1.a && !lastA) {
            targetDeg = 0.0;
        }
        if (gamepad1.b && !lastB) {
            targetDeg = 90.0;
        }
        if (gamepad1.x && !lastX) {
            targetDeg = 180.0;
        }
        if (gamepad1.y && !lastY) {
            targetDeg = -90.0;
        }
        if (gamepad1.dpad_up && !lastDpadUp) {
            targetDeg += 5.0;
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            targetDeg -= 5.0;
        }
        if (gamepad1.left_bumper && !lastLeftBumper) {
            previousSelection();
        }
        if (gamepad1.right_bumper && !lastRightBumper) {
            nextSelection();
        }

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastLeftBumper = gamepad1.left_bumper;
        lastRightBumper = gamepad1.right_bumper;
    }

    private void commandSelectedModules(SwerveSubsystem swerve) {
        double targetRad = Math.toRadians(targetDeg);
        if (selection == Selection.ALL || selection == Selection.FL) {
            swerve.getFrontLeft().alignTurningOnly(targetRad, false);
        }
        if (selection == Selection.ALL || selection == Selection.FR) {
            swerve.getFrontRight().alignTurningOnly(targetRad, false);
        }
        if (selection == Selection.ALL || selection == Selection.BL) {
            swerve.getBackLeft().alignTurningOnly(targetRad, false);
        }
        if (selection == Selection.ALL || selection == Selection.BR) {
            swerve.getBackRight().alignTurningOnly(targetRad, false);
        }

        // 沒被選到的 module 不應該繼續拿上一個 target 出力。
        if (selection != Selection.ALL && selection != Selection.FL) {
            swerve.getFrontLeft().stop();
        }
        if (selection != Selection.ALL && selection != Selection.FR) {
            swerve.getFrontRight().stop();
        }
        if (selection != Selection.ALL && selection != Selection.BL) {
            swerve.getBackLeft().stop();
        }
        if (selection != Selection.ALL && selection != Selection.BR) {
            swerve.getBackRight().stop();
        }
    }

    private void nextSelection() {
        Selection[] values = Selection.values();
        selection = values[(selection.ordinal() + 1) % values.length];
    }

    private void previousSelection() {
        Selection[] values = Selection.values();
        selection = values[(selection.ordinal() + values.length - 1) % values.length];
    }

    private void addModule(SwerveModule module) {
        telemetry.addData(module.getModuleName(),
                "%s cur %.1f tgt %.1f err %.1f out %.2f drive %.2f",
                module.getModuleState(),
                Math.toDegrees(module.getCurrentAngleRad()),
                Math.toDegrees(module.getTargetAngleRad()),
                Math.toDegrees(module.getTurningErrorRad()),
                module.getTurningOutput(),
                module.getDriveOutput());
    }
}
