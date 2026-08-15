package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.swerveutil.SlewRateLimiter;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveMath;

@TeleOp(name = "Swerve TeleOp Gear Ratio 1", group = "Swerve")
public class SwerveTeleOp extends LinearOpMode {
    private boolean fieldOriented = true;
    private boolean idleXLock = false;
    private boolean lastA;
    private boolean lastB;
    private boolean lastY;
    private boolean lastLeftBumper;
    private boolean lastDpadUp;
    private boolean lastDpadDown;
    private boolean lastDpadLeft;
    private boolean lastDpadRight;
    private double translationMultiplier = 0.35;
    private double rotationMultiplier = 0.35;

    @Override
    public void runOpMode() {
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap);
        SlewRateLimiter xLimiter = new SlewRateLimiter(
                DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond);
        SlewRateLimiter yLimiter = new SlewRateLimiter(
                DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond);
        SlewRateLimiter rotLimiter = new SlewRateLimiter(
                DriveConstants.kTeleDriveMaxAngularAccelerationUnitsPerSecond);

        telemetry.addLine("Swerve initialized");
        telemetry.addLine("Init: aligning modules to 0 deg when encoder reads are valid");
        telemetry.update();

        while (!isStarted() && !isStopRequested()) {
            swerve.alignAllModulesToZero();
            swerve.periodic();
            addModuleSummary(swerve);
            telemetry.update();
            idle();
        }

        if (isStopRequested()) {
            swerve.stopModules();
            return;
        }

        waitForStart();
        swerve.zeroHeading();
        ElapsedTime loopTimer = new ElapsedTime();
        int slowLoopCount = 0;

        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            if (loopMs > OIConstants.kLoopWarningMs) {
                slowLoopCount++;
            } else if (slowLoopCount > 0) {
                slowLoopCount--;
            }

            handleButtons(swerve);

            double xInput = SwerveMath.applyDeadband(-gamepad1.left_stick_y, OIConstants.kDeadband);
            double yInput = SwerveMath.applyDeadband(-gamepad1.left_stick_x, OIConstants.kDeadband);
            double rotInput = SwerveMath.applyDeadband(-gamepad1.right_stick_x, OIConstants.kDeadband);

            double xSpeed = xLimiter.calculate(xInput * translationMultiplier)
                    * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond;
            double ySpeed = yLimiter.calculate(yInput * translationMultiplier)
                    * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond;
            double rotSpeed = rotLimiter.calculate(rotInput * rotationMultiplier)
                    * DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond;

            boolean sticksIdle = Math.abs(xSpeed) < 0.001
                    && Math.abs(ySpeed) < 0.001
                    && Math.abs(rotSpeed) < 0.001;
            if (sticksIdle && idleXLock) {
                swerve.setXLockPose();
                swerve.stopDriveMotorsOnly();
            } else {
                swerve.drive(xSpeed, ySpeed, rotSpeed, fieldOriented);
            }

            swerve.periodic();

            telemetry.addData("Mode", fieldOriented ? "Field" : "Robot");
            telemetry.addData("Idle X Lock", idleXLock);
            telemetry.addData("Heading deg", "%.1f", swerve.getHeading());
            telemetry.addData("Speed Mult", "%.0f%%", translationMultiplier * 100.0);
            telemetry.addData("Turn Mult", "%.0f%%", rotationMultiplier * 100.0);
            telemetry.addData("Loop", "%.1f ms / %.1f Hz", loopMs, loopMs > 0.0 ? 1000.0 / loopMs : 0.0);
            if (slowLoopCount >= 3) {
                telemetry.addLine("WARNING: loop period repeatedly exceeded target");
            }
            addModuleSummary(swerve);
            telemetry.update();
        }

        swerve.stopModules();
    }

    private void handleButtons(SwerveSubsystem swerve) {
        if (gamepad1.a && !lastA) {
            swerve.zeroHeading();
        }
        lastA = gamepad1.a;

        if (gamepad1.b && !lastB) {
            swerve.reloadCalibration();
        }
        lastB = gamepad1.b;

        if (gamepad1.left_bumper && !lastLeftBumper) {
            fieldOriented = !fieldOriented;
        }
        lastLeftBumper = gamepad1.left_bumper;

        if (gamepad1.y && !lastY) {
            idleXLock = !idleXLock;
        }
        lastY = gamepad1.y;

        if (gamepad1.dpad_up && !lastDpadUp) {
            translationMultiplier = Math.min(1.0, translationMultiplier + 0.05);
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            translationMultiplier = Math.max(0.10, translationMultiplier - 0.05);
        }
        if (gamepad1.dpad_right && !lastDpadRight) {
            rotationMultiplier = Math.min(1.0, rotationMultiplier + 0.05);
        }
        if (gamepad1.dpad_left && !lastDpadLeft) {
            rotationMultiplier = Math.max(0.10, rotationMultiplier - 0.05);
        }
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
    }

    private void addModuleSummary(SwerveSubsystem swerve) {
        addModuleTelemetry(swerve.getFrontLeft());
        addModuleTelemetry(swerve.getFrontRight());
        addModuleTelemetry(swerve.getBackLeft());
        addModuleTelemetry(swerve.getBackRight());
    }

    private void addModuleTelemetry(SwerveModule module) {
        telemetry.addData(module.getModuleName(),
                "%s cur %.1f tgt %.1f err %.1f turn %.2f drive %.2f V %.2f bad %d",
                module.getModuleState(),
                Math.toDegrees(module.getCurrentAngleRad()),
                Math.toDegrees(module.getTargetAngleRad()),
                Math.toDegrees(module.getTurningErrorRad()),
                module.getTurningOutput(),
                module.getDriveOutput(),
                module.getLastVoltage(),
                module.getInvalidSampleCount());
    }
}
