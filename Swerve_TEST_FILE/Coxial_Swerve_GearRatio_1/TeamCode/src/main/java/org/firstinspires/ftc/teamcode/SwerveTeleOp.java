package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.swerve.dashboard.SwerveDashboardTelemetry;
import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.swerve.localization.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SlewRateLimiter;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveMath;

@TeleOp(name = "Swerve_TeleOp", group = "Swerve")
public class SwerveTeleOp extends LinearOpMode {
    private static final double kIdleSpeedThreshold = OIConstants.kIdleSpeedThresholdMps;

    // ===== Driver mode 狀態 =====
    // fieldOriented = true：搖桿方向以場地為基準。
    // fieldOriented = false：搖桿方向以機器人車頭為基準。
    private boolean fieldOriented = true;

    // Y 鍵切換：搖桿放開時是否讓四顆輪子擺成 X 型，增加抗推能力。
    private boolean idleXLock = false;

    // 這些 lastXXX 變數用來做「按鍵邊緣觸發」：
    // 只有按下去的瞬間觸發一次，不會因為按住不放而連續切換。
    private boolean lastA;
    private boolean lastB;
    private boolean lastY;
    private boolean lastLeftBumper;
    private boolean lastDpadUp;
    private boolean lastDpadDown;
    private boolean lastDpadLeft;
    private boolean lastDpadRight;
    private boolean calibrationReloadBlocked;
    private double translationMultiplier = SwerveTuning.teleopInitialTranslationMultiplier;
    private double rotationMultiplier = SwerveTuning.teleopInitialRotationMultiplier;

    // SlewRateLimiter 內部會記住上一圈輸出，所以必須跨 loop 存活，不能每圈重建。
    private SlewRateLimiter xLimiter;
    private SlewRateLimiter yLimiter;
    private SlewRateLimiter rotLimiter;

    @Override
    public void runOpMode() {
        // ===== 硬體與 telemetry 初始化 =====
        // SwerveSubsystem 負責四顆 module、陀螺儀、kinematics 和整體 drive 指令。
        // 陀螺儀依 Constants.DriveConstants.kUsePinpoint 自動選 Pinpoint 或 Control Hub IMU。
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap);

        // Panels Graph / Telemetry：會把角度、PID error、輸出、電壓等資料送到瀏覽器。
        SwerveDashboardTelemetry dashboardTelemetry = new SwerveDashboardTelemetry();

        initializeInputLimiters();

        telemetry.addLine("Swerve initialized");
        telemetry.addLine("Init: aligning modules to 0 deg when encoder reads are valid");
        addHeadingTelemetry(swerve);
        telemetry.update();

        // Init 階段：還沒按 Start 前，嘗試把四顆輪子溫和地對到 0 度。
        // 如果 encoder 還沒有有效讀值，SwerveModule 內部會自動鎖住輸出為 0，避免亂動。
        while (!isStarted() && !isStopRequested()) {
            swerve.periodic();
            swerve.alignAllModulesToZero();
            addHeadingTelemetry(swerve);
            addModuleSummary(swerve);
            telemetry.update();
            idle();
        }

        if (isStopRequested()) {
            swerve.stopModules();
            return;
        }

        waitForStart();
        // Do not carry a joystick position from the pre-start period into the
        // first control cycle. Start each limiter from a stopped command.
        xLimiter.reset(0.0);
        yLimiter.reset(0.0);
        rotLimiter.reset(0.0);
        swerve.zeroHeading();
        ElapsedTime loopTimer = new ElapsedTime();
        int slowLoopCount = 0;

        while (opModeIsActive()) {
            // ===== Loop time 監控 =====
            // 監控 loop time。Swerve 對更新頻率敏感，loop 太慢時 PID 會比較容易震盪。
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            if (loopMs > OIConstants.kLoopWarningMs) {
                slowLoopCount++;
            } else if (slowLoopCount > 0) {
                slowLoopCount--;
            }

            // ===== 駕駛輸入與底盤控制 =====
            DriveCommand command = readDriveCommand();
            handleButtons(swerve, command.isIdle());
            // One cached absolute-encoder sample per loop.  Drive, X-lock and
            // telemetry below consume this snapshot instead of refreshing it
            // repeatedly inside command methods.
            swerve.periodic();
            applyDriveCommand(swerve, command);

            // ===== Driver Station / Panels telemetry =====
            addDriverTelemetry(swerve, dashboardTelemetry, loopMs, slowLoopCount);

            // 送到 Panels Graph。Driver Station telemetry 仍然會正常顯示。
            dashboardTelemetry.send(telemetry, swerve, loopMs,
                    command.xSpeedMetersPerSecond,
                    command.ySpeedMetersPerSecond,
                    command.rotationRadiansPerSecond);
            telemetry.update();
            idle();
        }

        swerve.stopModules();
    }

    private void handleButtons(SwerveSubsystem swerve, boolean driveIdle) {
        // ===== 按鍵 edge-trigger 處理 =====
        calibrationReloadBlocked = false;

        // A：歸零目前陀螺儀（Pinpoint 或 Control Hub IMU）的 heading，
        // 只影響 field-oriented 的方向基準；Pinpoint 的 x/y 位置會保留。
        if (gamepad1.a && !lastA) {
            swerve.zeroHeading();
        }
        lastA = gamepad1.a;

        // B：停止時重新讀取 SharedPreferences 裡儲存的 forward offset。
        // 行進中拒絕 reload，避免輪角基準突然改變造成轉向跳動。
        if (gamepad1.b && !lastB) {
            if (driveIdle) {
                swerve.reloadCalibration();
            } else {
                calibrationReloadBlocked = true;
            }
        }
        lastB = gamepad1.b;

        // Left bumper：切換 field-oriented / robot-oriented。
        if (gamepad1.left_bumper && !lastLeftBumper) {
            fieldOriented = !fieldOriented;
        }
        lastLeftBumper = gamepad1.left_bumper;

        // Y：切換 idle X-lock。打開後搖桿放開會鎖成 X 型。
        if (gamepad1.y && !lastY) {
            idleXLock = !idleXLock;
        }
        lastY = gamepad1.y;

        if (gamepad1.dpad_up && !lastDpadUp) {
            translationMultiplier = Math.min(1.0,
                    translationMultiplier + safeStep(SwerveTuning.teleopTranslationMultiplierStep));
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            translationMultiplier = Math.max(SwerveTuning.teleopMinMultiplier,
                    translationMultiplier - safeStep(SwerveTuning.teleopTranslationMultiplierStep));
        }
        if (gamepad1.dpad_right && !lastDpadRight) {
            rotationMultiplier = Math.min(1.0,
                    rotationMultiplier + safeStep(SwerveTuning.teleopRotationMultiplierStep));
        }
        if (gamepad1.dpad_left && !lastDpadLeft) {
            rotationMultiplier = Math.max(SwerveTuning.teleopMinMultiplier,
                    rotationMultiplier - safeStep(SwerveTuning.teleopRotationMultiplierStep));
        }
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
    }

    private void initializeInputLimiters() {
        // SlewRateLimiter 讓搖桿輸入不要瞬間跳變，降低車子暴衝與 module 突然大轉角。
        xLimiter = new SlewRateLimiter(DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond);
        yLimiter = new SlewRateLimiter(DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond);
        rotLimiter = new SlewRateLimiter(
                DriveConstants.kTeleDriveMaxAngularAccelerationUnitsPerSecond);
    }

    private DriveCommand readDriveCommand() {
        // FTC gamepad 推上通常是負值，所以前進軸要取負號，讓「推上 = 前進」。
        double xInput = safeStickInput(-gamepad1.left_stick_y);
        double yInput = safeStickInput(gamepad1.left_stick_x);
        double rotInput = safeStickInput(gamepad1.right_stick_x);

        // Panels can edit the multipliers while TeleOp is running. Clamp or
        // replace malformed values before they reach the slew limiters.
        translationMultiplier = safeMultiplier(translationMultiplier);
        rotationMultiplier = safeMultiplier(rotationMultiplier);

        // 搖桿值先經過倍率與加速度限制，再轉成真實速度單位。
        double xSpeed = xLimiter.calculate(xInput * translationMultiplier)
                * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond;
        double ySpeed = yLimiter.calculate(yInput * translationMultiplier)
                * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond;
        double rotSpeed = rotLimiter.calculate(rotInput * rotationMultiplier)
                * DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond;

        return new DriveCommand(xSpeed, ySpeed, rotSpeed);
    }

    private double safeStickInput(double value) {
        if (!Double.isFinite(value)) {
            return 0.0;
        }
        return SwerveMath.applyDeadband(SwerveMath.clamp(value, -1.0, 1.0),
                OIConstants.kDeadband);
    }

    private double safeMultiplier(double value) {
        double minimum = Double.isFinite(SwerveTuning.teleopMinMultiplier)
                ? SwerveMath.clamp(SwerveTuning.teleopMinMultiplier, 0.0, 1.0)
                : 0.10;
        return Double.isFinite(value) ? SwerveMath.clamp(value, minimum, 1.0) : minimum;
    }

    private double safeStep(double value) {
        return Double.isFinite(value) ? SwerveMath.clamp(Math.abs(value), 0.0, 1.0) : 0.0;
    }

    private void applyDriveCommand(SwerveSubsystem swerve, DriveCommand command) {
        if (command.isIdle() && idleXLock) {
            // X-Lock 模式：搖桿放開時輪子擺成 X 型，但 drive motor 保持 0。
            swerve.setXLockPose();
            swerve.stopDriveMotorsOnly();
        } else {
            // 一般駕駛：把 x/y/旋轉速度交給 subsystem 做 swerve kinematics。
            swerve.drive(command.xSpeedMetersPerSecond,
                    command.ySpeedMetersPerSecond,
                    command.rotationRadiansPerSecond,
                    fieldOriented);
        }
    }

    private void addDriverTelemetry(SwerveSubsystem swerve,
                                    SwerveDashboardTelemetry dashboardTelemetry,
                                    double loopMs,
                                    int slowLoopCount) {
        if (!fieldOriented) {
            telemetry.addData("Mode", "Robot");
        } else if (swerve.isHeadingAvailable()) {
            telemetry.addData("Mode", "Field (%s)", swerve.getHeadingSource().getDisplayName());
        } else {
            telemetry.addData("Mode", "Robot (Field unavailable: no valid heading)");
        }
        telemetry.addData("Idle X Lock", idleXLock);
        addHeadingTelemetry(swerve);
        telemetry.addData("Speed Mult", "%.0f%%", translationMultiplier * 100.0);
        telemetry.addData("Turn Mult", "%.0f%%", rotationMultiplier * 100.0);
        telemetry.addData("Loop", "%.1f ms / %.1f Hz",
                loopMs, loopMs > 0.0 ? 1000.0 / loopMs : 0.0);
        telemetry.addData("Panels", dashboardTelemetry.isAvailable()
                ? "available at robot-ip:8001" : "not detected; DS telemetry still active");
        if (calibrationReloadBlocked) {
            telemetry.addLine("B reload ignored while moving; release sticks and press B again");
        }
        if (slowLoopCount >= 3) {
            telemetry.addLine("WARNING: loop period repeatedly exceeded target");
        }
        addModuleSummary(swerve);
    }

    private void addHeadingTelemetry(SwerveSubsystem swerve) {
        // 依照目前陀螺儀來源顯示不同的角度 / 位置說明：
        // Pinpoint -> 角度 + x/y 位置；Control Hub IMU -> 只有角度。
        SwerveSubsystem.HeadingSource source = swerve.getHeadingSource();
        telemetry.addData("Gyro", source.getDisplayName()
                + (swerve.isPinpointFallbackActive() ? " (Pinpoint fallback)" : ""));
        telemetry.addData("Gyro Reason", swerve.getHeadingSourceReason());

        switch (source) {
            case PINPOINT: {
                PinpointLocalizer pinpoint = swerve.getPinpointLocalizer();
                Pose2d pose = swerve.getPose();
                telemetry.addData("Pinpoint Status", "%s / device %s",
                        pinpoint.getStatus(), pinpoint.getDeviceStatusName());
                telemetry.addData("Pinpoint Heading deg", "%.1f", swerve.getHeading());
                telemetry.addData("Pinpoint Position m", "x %.3f  y %.3f",
                        pose.getX(), pose.getY());
                break;
            }
            case CONTROL_HUB_IMU:
                telemetry.addData("IMU Heading deg", "%.1f", swerve.getHeading());
                telemetry.addData("Position", "N/A (Control Hub IMU reports heading only)");
                break;
            default:
                telemetry.addData("Heading", "unavailable - Robot Mode only");
                telemetry.addData("Position", "unavailable");
                break;
        }
    }

    private void addModuleSummary(SwerveSubsystem swerve) {
        addModuleTelemetry(swerve.getFrontLeft());
        addModuleTelemetry(swerve.getFrontRight());
        addModuleTelemetry(swerve.getBackLeft());
        addModuleTelemetry(swerve.getBackRight());
    }

    private void addModuleTelemetry(SwerveModule module) {
        // 每顆 module 的精簡狀態：
        // cur/tgt/err 看轉向 PID，turn/drive 看輸出，V/bad 看 encoder 健康度。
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

    private static class DriveCommand {
        final double xSpeedMetersPerSecond;
        final double ySpeedMetersPerSecond;
        final double rotationRadiansPerSecond;

        DriveCommand(double xSpeedMetersPerSecond,
                     double ySpeedMetersPerSecond,
                     double rotationRadiansPerSecond) {
            this.xSpeedMetersPerSecond = xSpeedMetersPerSecond;
            this.ySpeedMetersPerSecond = ySpeedMetersPerSecond;
            this.rotationRadiansPerSecond = rotationRadiansPerSecond;
        }

        boolean isIdle() {
            return Math.abs(xSpeedMetersPerSecond) < kIdleSpeedThreshold
                    && Math.abs(ySpeedMetersPerSecond) < kIdleSpeedThreshold
                    && Math.abs(rotationRadiansPerSecond) < kIdleSpeedThreshold;
        }
    }
}
