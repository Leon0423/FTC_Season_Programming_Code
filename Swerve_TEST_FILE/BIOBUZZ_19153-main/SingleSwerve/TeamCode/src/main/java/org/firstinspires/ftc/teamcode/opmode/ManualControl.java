package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveModuleState;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystem.Intake;

import java.util.Locale;

@TeleOp(name = "TeleOp")
public class ManualControl extends OpObject {
    private static final double STOP_SPEED_IN_S = OIConstants.kStopSpeedInPerSec;
    private static final double INCH_TO_METER = 0.0254;
    private static final double ACCEL_LIMIT_PER_SEC = OIConstants.kAccelLimitPerSec;
    private static final double DECEL_LIMIT_PER_SEC = OIConstants.kDecelLimitPerSec;
    private static final double MAX_TURN_RATE_RAD_PER_SEC = OIConstants.kMaxTurnRateRadPerSec;
    private static final double MAX_HEADING_LEAD_RAD = OIConstants.kMaxHeadingLeadRad;
    private static final double HEADING_LOOKAHEAD_SEC = OIConstants.kHeadingLookaheadSec;
    private static final double MIN_ALIGN_DRIVE_SCALE = OIConstants.kMinAlignDriveScale;

    private double headingOffset;
    private double targetFwd = 0.0;
    private double targetStr = 0.0;
    private double targetTurn = 0.0;
    private double curFwd = 0.0;
    private double curStr = 0.0;
    private double curTurn = 0.0;
    private double targetHeading = 0.0;
    private final double[] lastCmdAngles = new double[4];
    private long lastDriveLoopNs = 0L;
    private DcMotorEx lf;
    private TelemetryManager panelsTelemetry;
    private VoltageSensor voltageSensor;
    private double cachedVolts = 12.0;
    private long lastVoltNs = 0L;

    // 速度與「靜止 → 最大速度」加速計時紀錄
    private double currentSpeedInS = 0.0;
    private double maxSpeedInS = 0.0;
    private double timeToMaxSpeedSec = 0.0;
    private double lastRunPeakSpeedInS = 0.0;
    private double lastRunTimeToPeakSec = 0.0;
    private boolean wasStationary = true;
    private boolean accelActive = false;
    private long accelStartNs = 0L;

    private void resetSpeedStats() {
        currentSpeedInS = 0.0;
        maxSpeedInS = 0.0;
        timeToMaxSpeedSec = 0.0;
        lastRunPeakSpeedInS = 0.0;
        lastRunTimeToPeakSec = 0.0;
        wasStationary = true;
        accelActive = false;
        accelStartNs = 0L;
        resetMaxLoopMs();
    }

    @Override
    public void Init() {
        lf = Config.isDrivetrainEnable ? hardwareMap.tryGet(DcMotorEx.class, "lf") : null;
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        voltageSensor = null;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            voltageSensor = s;
            break;
        }
        lastVoltNs = 0L;
    }

    @Override
    public void Start() {
        Follower follower = Drivetrain.getInstance().getFollower();
        if (follower == null) {
            return;
        }
        if (OpModeStorage.autonomousEndPose != null) {
            follower.setPose(OpModeStorage.autonomousEndPose);
        }
        follower.update();

        double currentHeading = (OpModeStorage.autonomousEndPose != null)
                ? OpModeStorage.autonomousEndPose.heading()
                : follower.pose().heading();
        switch (OpModeStorage.team) {
            case Blue:
                headingOffset = currentHeading - Math.toRadians(180);
                break;
            case Red:
                headingOffset = currentHeading - Math.toRadians(0);
                break;
        }

        targetFwd = 0.0;
        targetStr = 0.0;
        targetTurn = 0.0;
        curFwd = 0.0;
        curStr = 0.0;
        curTurn = 0.0;
        targetHeading = follower.pose().heading();
        SwerveModule[] modules = Constants.getSwerveModules();
        if (modules != null && Config.drivetrainType == Config.DrivetrainType.SWERVE) {
            Drivetrain.getInstance().setDirectDriveMode(true);
            for (int i = 0; i < 4; i++) {
                modules[i].update();
                lastCmdAngles[i] = modules[i].getTurningPosition();
            }
        }
        lastDriveLoopNs = System.nanoTime();
        resetSpeedStats();
    }

    private void setTargetDirection(double fwd, double str) {
        targetFwd = fwd;
        targetStr = str;
    }

    private void setTargetTurn(double turn) {
        targetTurn = turn;
    }

    private void setTargetHeading(double headingRad) {
        targetHeading = wrapRadians(headingRad);
    }

    private static double stepToward(double now, double target, double maxAccelStep, double maxDecelStep) {
        boolean isDecelerating = (target == 0.0)
                || (Math.signum(target) == Math.signum(now) && Math.abs(target) < Math.abs(now));
        double maxStep = isDecelerating ? maxDecelStep : maxAccelStep;
        double delta = target - now;
        if (delta > maxStep) return now + maxStep;
        if (delta < -maxStep) return now - maxStep;
        return target;
    }

    private static double wrapRadians(double rad) {
        while (rad > Math.PI) rad -= 2.0 * Math.PI;
        while (rad < -Math.PI) rad += 2.0 * Math.PI;
        return rad;
    }

    private void applyDriveOutput(Follower follower, double currentHeading, double dt) {
        double maxAccelStep = ACCEL_LIMIT_PER_SEC * dt;
        double maxDecelStep = DECEL_LIMIT_PER_SEC * dt;
        curFwd = stepToward(curFwd, targetFwd, maxAccelStep, maxDecelStep);
        curStr = stepToward(curStr, targetStr, maxAccelStep, maxDecelStep);
        curTurn = stepToward(curTurn, targetTurn, maxAccelStep, maxDecelStep);

        if (Math.abs(curTurn) > 0.0) {
            double nextHeading = wrapRadians(targetHeading + curTurn * MAX_TURN_RATE_RAD_PER_SEC * dt);
            double lead = wrapRadians(nextHeading - currentHeading);
            if (lead > MAX_HEADING_LEAD_RAD) {
                nextHeading = wrapRadians(currentHeading + MAX_HEADING_LEAD_RAD);
            } else if (lead < -MAX_HEADING_LEAD_RAD) {
                nextHeading = wrapRadians(currentHeading - MAX_HEADING_LEAD_RAD);
            }
            setTargetHeading(nextHeading);
        }

        // 常態鎖 Heading（PD 控制 + 角速度前瞻預測：predictedHeading = currentHeading + omega * lookahead）
        double omega = follower.velocity().omega;
        double effectiveTargetHeading = wrapRadians(targetHeading - omega * HEADING_LOOKAHEAD_SEC);
        DrivePowers headingOnly = ManualDrive.headingLock(
                follower, Config.teleopHeadingPID, new DrivePowers(0.0, 0.0, 0.0), effectiveTargetHeading
        );
        double headingTurn = headingOnly.turn();

        SwerveModule[] modules = Constants.getSwerveModules();
        if (modules != null && Config.drivetrainType == Config.DrivetrainType.SWERVE) {
            double relHeading = currentHeading - headingOffset;
            double cos = Math.cos(relHeading);
            double sin = Math.sin(relHeading);
            double maxSpeed = DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
            double maxOmega = DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond;

            // 1. 指令方向 → 決定 4 顆 Servo 目標角度（不跟加減速馬力，且不因馬力歸零而中斷）
            double cmdVx = (targetFwd * cos + targetStr * sin) * maxSpeed;
            double cmdVy = (-targetFwd * sin + targetStr * cos) * maxSpeed;
            double cmdOmega = headingTurn * maxOmega;
            SwerveModuleState[] cmdStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(
                    new ChassisSpeeds(cmdVx, cmdVy, cmdOmega)
            );
            for (int i = 0; i < 4; i++) {
                if (Math.abs(cmdStates[i].speedMetersPerSecond) > 1e-4) {
                    lastCmdAngles[i] = cmdStates[i].angle.getRadians();
                }
            }

            // 2. 加減速後的馬力 → 投影到指令輪向後正規化
            double rampedVx = (curFwd * cos + curStr * sin) * maxSpeed;
            double rampedVy = (-curFwd * sin + curStr * cos) * maxSpeed;
            double rampedOmega = headingTurn * maxOmega;
            SwerveModuleState[] rampedStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(
                    new ChassisSpeeds(rampedVx, rampedVy, rampedOmega)
            );
            double[] drivePowers = new double[4];
            double maxAbsPower = 1.0;
            for (int i = 0; i < 4; i++) {
                double p = (rampedStates[i].speedMetersPerSecond / maxSpeed)
                        * Math.cos(rampedStates[i].angle.getRadians() - lastCmdAngles[i]);
                drivePowers[i] = p;
                if (Math.abs(p) > maxAbsPower) {
                    maxAbsPower = Math.abs(p);
                }
            }

            // 3. 初動輪向對齊保護（線性正比、無跳變：最大輪向誤差 0°→1.0、90°→MIN_ALIGN_DRIVE_SCALE）
            double maxWheelErr = 0.0;
            for (int i = 0; i < 4; i++) {
                modules[i].update();
                double err = wrapRadians(lastCmdAngles[i] - modules[i].getTurningPosition());
                if (Math.abs(err) > Math.PI / 2.0) {
                    err = wrapRadians(err + Math.PI);
                }
                double absErr = Math.abs(err);
                if (absErr > maxWheelErr) {
                    maxWheelErr = absErr;
                }
            }
            double alignRatio = Math.min(1.0, maxWheelErr / (Math.PI / 2.0));
            double globalAlignScale = 1.0 - (1.0 - MIN_ALIGN_DRIVE_SCALE) * alignRatio;

            // 4. 統一輸出：Servo 最短路徑跟指令角度（ignoreAngle = false），驅動馬力套用線性對齊比例
            for (int i = 0; i < 4; i++) {
                double finalPower = (drivePowers[i] / maxAbsPower) * globalAlignScale;
                modules[i].setDesiredPower(lastCmdAngles[i], finalPower, false);
            }
            return;
        }

        // Mecanum 等其他底盤維持原 Pedro 輸出
        DrivePowers powers = ManualDrive.fieldCentric(curFwd, curStr, 0.0, currentHeading - headingOffset);
        powers = ManualDrive.headingLock(follower, Config.teleopHeadingPID, powers, effectiveTargetHeading);
        ManualDrive.driveOrHold(follower, powers);
    }

    @Override
    public void Loop() {
        // ==========================
        // drive（更新階段：設定 target direction & target turn / heading）
        // ==========================
        Follower follower = Drivetrain.getInstance().getFollower();
        long nowNs = System.nanoTime();
        double dt = (lastDriveLoopNs == 0L) ? 0.0 : Math.min(0.1, Math.max(0.0, (nowNs - lastDriveLoopNs) * 1e-9));
        lastDriveLoopNs = nowNs;

        double currentHeading = 0.0;
        double fwd = 0.0;
        double str = 0.0;
        if (follower != null) {
            currentHeading = follower.pose().heading();

            if (gamepad1.aWasPressed()) {
                headingOffset = currentHeading;
                setTargetHeading(currentHeading);
                curTurn = 0.0;
            }

            fwd = Math.abs(gamepad1.left_stick_y) > 0.05 ? -gamepad1.left_stick_y : 0.0;
            str = Math.abs(gamepad1.left_stick_x) > 0.05 ? -gamepad1.left_stick_x : 0.0;
            double turn = Math.abs(gamepad1.right_stick_x) > 0.08 ? -gamepad1.right_stick_x : 0.0;

            setTargetDirection(fwd, str);
            setTargetTurn(turn);

            // 速度量測與「靜止 -> 最大速度」計時（按 D-pad Down 可重設紀錄）
            if (gamepad1.dpadDownWasPressed()) {
                resetSpeedStats();
            }
            Velocity vel = follower.velocity();
            currentSpeedInS = Math.hypot(vel.vx, vel.vy);
            boolean isStationary = currentSpeedInS < STOP_SPEED_IN_S;
            boolean stickMoved = Math.abs(fwd) > 0.0 || Math.abs(str) > 0.0;
            if (isStationary) {
                wasStationary = true;
                if (!stickMoved) {
                    accelActive = false;
                } else if (!accelActive) {
                    accelActive = true;
                    accelStartNs = System.nanoTime();
                    lastRunPeakSpeedInS = currentSpeedInS;
                    lastRunTimeToPeakSec = 0.0;
                }
            } else {
                if (wasStationary && !accelActive) {
                    accelActive = true;
                    accelStartNs = System.nanoTime();
                    lastRunPeakSpeedInS = currentSpeedInS;
                    lastRunTimeToPeakSec = 0.0;
                }
                wasStationary = false;
                if (accelActive) {
                    double elapsedSec = (System.nanoTime() - accelStartNs) * 1e-9;
                    if (currentSpeedInS > lastRunPeakSpeedInS) {
                        lastRunPeakSpeedInS = currentSpeedInS;
                        lastRunTimeToPeakSec = elapsedSec;
                    }
                    if (currentSpeedInS > maxSpeedInS) {
                        maxSpeedInS = currentSpeedInS;
                        timeToMaxSpeedSec = elapsedSec;
                    }
                } else if (currentSpeedInS > maxSpeedInS) {
                    maxSpeedInS = currentSpeedInS;
                }
            }

            if (Debug.isLogCycle()) {
                Pose currentPose = follower.pose();
                Debug.Log("pose:(", Math.round(currentPose.x()), ",", Math.round(currentPose.y()), ")");
                Debug.Log(String.format(Locale.US, "speed: %.1f in/s (%.2f m/s)",
                        currentSpeedInS, currentSpeedInS * INCH_TO_METER));
                Debug.Log(String.format(Locale.US, "maxSpeed: %.1f in/s (%.2f m/s) | 0->max: %.2f s",
                        maxSpeedInS, maxSpeedInS * INCH_TO_METER, timeToMaxSpeedSec));
                Debug.Log(String.format(Locale.US, "lastAccel: %.1f in/s in %.2f s (dpad_down 重設)",
                        lastRunPeakSpeedInS, lastRunTimeToPeakSec));

                if (panelsTelemetry != null) {
                    panelsTelemetry.addData("loopMs", String.format(Locale.US, "%.2f", getLoopMs()));
                    panelsTelemetry.addData("avgLoopMs", String.format(Locale.US, "%.2f", getAvgLoopMs()));
                    panelsTelemetry.addData("maxLoopMs", String.format(Locale.US, "%.2f", getMaxLoopMs()));
                    panelsTelemetry.addData("loopHz", String.format(Locale.US, "%.0f", getLoopHz()));
                    panelsTelemetry.addData("speed_in_s", String.format(Locale.US, "%.1f", currentSpeedInS));
                    panelsTelemetry.addData("speed_m_s", String.format(Locale.US, "%.2f", currentSpeedInS * INCH_TO_METER));
                    panelsTelemetry.addData("maxSpeed_in_s", String.format(Locale.US, "%.1f", maxSpeedInS));
                    if (voltageSensor != null && System.nanoTime() - lastVoltNs >= 250_000_000L) {
                        lastVoltNs = System.nanoTime();
                        double v = voltageSensor.getVoltage();
                        if (Double.isFinite(v) && v > 0.5) cachedVolts = v;
                    }
                    panelsTelemetry.addData("batteryVolts", String.format(Locale.US, "%.2f", cachedVolts));
                    Pose curPose = follower.pose();
                    panelsTelemetry.addData("poseX", String.format(Locale.US, "%.2f", curPose.x()));
                    panelsTelemetry.addData("poseY", String.format(Locale.US, "%.2f", curPose.y()));
                    panelsTelemetry.addData("maxSpeed_m_s", String.format(Locale.US, "%.2f", maxSpeedInS * INCH_TO_METER));
                    panelsTelemetry.addData("timeToMaxSec", String.format(Locale.US, "%.2f", timeToMaxSpeedSec));
                    panelsTelemetry.addData("lastAccelPeak_in_s", String.format(Locale.US, "%.1f", lastRunPeakSpeedInS));
                    panelsTelemetry.addData("lastAccelSec", String.format(Locale.US, "%.2f", lastRunTimeToPeakSec));
                    if (lf != null) {
                        Debug.Log("lfPower", lf.getPower());
                    }
                    panelsTelemetry.update();
                }
            }
        } else if (Debug.isLogCycle() && panelsTelemetry != null) {
            panelsTelemetry.addData("loopMs", String.format(Locale.US, "%.2f", getLoopMs()));
            panelsTelemetry.addData("avgLoopMs", String.format(Locale.US, "%.2f", getAvgLoopMs()));
            panelsTelemetry.addData("maxLoopMs", String.format(Locale.US, "%.2f", getMaxLoopMs()));
            panelsTelemetry.addData("loopHz", String.format(Locale.US, "%.0f", getLoopHz()));
            panelsTelemetry.addData("drivetrain", Config.isDrivetrainEnable ? "MISSING" : "DISABLED");
            panelsTelemetry.update();
        }

        // ==========================
        // intake
        // ==========================
        if (gamepad1.left_trigger > 0.5) {
            Intake.setMode(Intake.Mode.INTAKE);
        } else if (gamepad1.right_trigger > 0.5) {
            Intake.setMode(Intake.Mode.SHOOT);
        } else if (gamepad1.left_bumper) {
            Intake.setMode(Intake.Mode.OUT);
        } else {
            Intake.setMode(Intake.Mode.IDLE);
        }

        if (Debug.isLogCycle()) {
            Pose targetPose = AimTarget.getInstance().getTargetPose();
            if (targetPose != null) {
                Debug.Log("targetPose:(", Math.round(targetPose.x()), ",", Math.round(targetPose.y()), ")");
            }
        }

        // ==========================
        // 更新尾段：統一對帳並輸出底盤馬力
        // ==========================
        if (follower != null) {
            applyDriveOutput(follower, currentHeading, dt);
        }
    }

    @Override
    public void Stop() {
        Drivetrain.getInstance().setDirectDriveMode(false);
        SwerveModule[] modules = Constants.getSwerveModules();
        if (modules != null) {
            for (int i = 0; i < 4; i++) {
                modules[i].stop();
            }
        }
    }
}
