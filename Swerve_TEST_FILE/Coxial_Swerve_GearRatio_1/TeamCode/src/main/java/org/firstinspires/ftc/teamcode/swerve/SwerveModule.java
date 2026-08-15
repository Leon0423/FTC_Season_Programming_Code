package org.firstinspires.ftc.teamcode.swerve;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants.CalibrationConstants;
import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.swerveutil.Rotation2d;
import org.firstinspires.ftc.teamcode.swerveutil.SimplePidController;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveMath;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveModuleState;

public class SwerveModule {
    public enum ModuleState {
        WAITING_FOR_FIRST_VALID_READ,
        OK,
        FAULT
    }

    private final String moduleName;
    private final DcMotorEx driveMotor;
    private final CRServo turningServo;
    private final AnalogInput absoluteEncoder;
    private final boolean analogReversed;
    private final double fallbackOffsetRad;
    private final String offsetPreferenceKey;
    private final SharedPreferences offsetPreferences;
    private final SimplePidController turningPid;
    private final SimplePidController drivePid;

    private ModuleState moduleState = ModuleState.WAITING_FOR_FIRST_VALID_READ;
    private double savedForwardOffsetRad;
    private double lastValidAngleRad;
    private double currentAngleRad;
    private double targetAngleRad;
    private double targetSpeedMps;
    private double turningErrorRad;
    private double turningOutput;
    private double driveOutput;
    private double lastVoltage;
    private int invalidSampleCount;
    private int validRecoveryCount;
    private boolean hasAcceptedAngle;
    private boolean angleAnchorStale;

    public SwerveModule(HardwareMap hardwareMap,
                        String moduleName,
                        String driveMotorName,
                        String turningServoName,
                        String absoluteEncoderName,
                        boolean driveReversed,
                        boolean turningServoReversed,
                        boolean analogReversed,
                        double fallbackOffsetRad,
                        String offsetPreferenceKey) {
        this.moduleName = moduleName;
        this.analogReversed = analogReversed;
        this.fallbackOffsetRad = fallbackOffsetRad;
        this.offsetPreferenceKey = offsetPreferenceKey;
        offsetPreferences = hardwareMap.appContext.getSharedPreferences(
                CalibrationConstants.kPrefsName, Context.MODE_PRIVATE);
        savedForwardOffsetRad = loadSavedForwardOffset();

        driveMotor = hardwareMap.get(DcMotorEx.class, driveMotorName);
        driveMotor.setDirection(driveReversed
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        driveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        driveMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        driveMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        turningServo = hardwareMap.get(CRServo.class, turningServoName);
        turningServo.setDirection(turningServoReversed
                ? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);

        absoluteEncoder = hardwareMap.get(AnalogInput.class, absoluteEncoderName);
        turningPid = new SimplePidController(
                ModuleConstants.kTurnP,
                ModuleConstants.kTurnI,
                ModuleConstants.kTurnD,
                ModuleConstants.kTurnIntegralMin,
                ModuleConstants.kTurnIntegralMax);
        drivePid = new SimplePidController(
                ModuleConstants.kDriveP,
                ModuleConstants.kDriveI,
                ModuleConstants.kDriveD,
                -1.0,
                1.0);

        forceOutputsZero();
    }

    public boolean refreshAngle() {
        double voltage;
        double newAngle;
        try {
            voltage = absoluteEncoder.getVoltage();
            lastVoltage = voltage;
            if (voltage < ModuleConstants.kAnalogMinValidVolts
                    || voltage > ModuleConstants.kAnalogMaxValidVolts) {
                rejectInvalidSample();
                return false;
            }
            newAngle = voltageToCalibratedAngleRad(voltage);
        } catch (RuntimeException e) {
            rejectInvalidSample();
            return false;
        }

        if (!hasAcceptedAngle || angleAnchorStale) {
            acceptAngleWithoutSpikeCheck(newAngle);
            return true;
        }

        double delta = Math.abs(SwerveMath.angleDifferenceRad(newAngle, lastValidAngleRad));
        if (delta > ModuleConstants.kAnalogMaxDeltaRadPerLoop) {
            rejectInvalidSample();
            return false;
        }

        acceptAnchoredAngle(newAngle);
        return true;
    }

    public void reloadCalibration() {
        savedForwardOffsetRad = loadSavedForwardOffset();
        markAnchorStale();
        refreshAngle();
    }

    public void saveCurrentPositionAsForward() {
        double voltage = absoluteEncoder.getVoltage();
        if (voltage < ModuleConstants.kAnalogMinValidVolts
                || voltage > ModuleConstants.kAnalogMaxValidVolts) {
            return;
        }
        double rawWheelAngle = voltageToRawWheelAngleRad(voltage);
        savedForwardOffsetRad = SwerveMath.normalizeRadians(rawWheelAngle);
        offsetPreferences.edit()
                .putFloat(offsetPreferenceKey, (float) savedForwardOffsetRad)
                .apply();
        markAnchorStale();
        refreshAngle();
    }

    public void clearSavedOffset() {
        offsetPreferences.edit().remove(offsetPreferenceKey).apply();
        savedForwardOffsetRad = fallbackOffsetRad;
        markAnchorStale();
        refreshAngle();
    }

    public void setDesiredState(SwerveModuleState desiredState) {
        setDesiredState(desiredState, false);
    }

    public void setDesiredState(SwerveModuleState desiredState, boolean initMode) {
        refreshAngle();
        if (!isSafeToCommand()) {
            forceOutputsZero();
            return;
        }

        SwerveModuleState optimized = SwerveModuleState.optimize(
                desiredState, Rotation2d.fromRadians(currentAngleRad));
        targetAngleRad = optimized.angle.getRadians();
        targetSpeedMps = optimized.speedMetersPerSecond;

        double maxTurnOutput = initMode ? ModuleConstants.kTurnInitMaxOutput
                : ModuleConstants.kTurnMaxOutput;
        updateTurningOutput(maxTurnOutput);

        if (initMode) {
            driveOutput = 0.0;
            driveMotor.setPower(0.0);
            return;
        }

        updateDriveOutput();
    }

    public void alignToZeroForInit() {
        setDesiredState(new SwerveModuleState(0.0, Rotation2d.fromRadians(0.0)), true);
    }

    public void alignTurningOnly(double targetAngleRad, boolean initMode) {
        refreshAngle();
        if (!isSafeToCommand()) {
            forceOutputsZero();
            return;
        }
        this.targetAngleRad = SwerveMath.normalizeRadians(targetAngleRad);
        targetSpeedMps = 0.0;
        driveOutput = 0.0;
        driveMotor.setPower(0.0);
        updateTurningOutput(initMode ? ModuleConstants.kTurnInitMaxOutput
                : ModuleConstants.kTurnMaxOutput);
    }

    public void stop() {
        forceOutputsZero();
    }

    public void stopDriveOnly() {
        driveOutput = 0.0;
        driveMotor.setPower(0.0);
    }

    public SwerveModuleState getState() {
        refreshAngle();
        return new SwerveModuleState(getDriveVelocityMetersPerSecond(),
                Rotation2d.fromRadians(currentAngleRad));
    }

    public boolean isSafeToCommand() {
        return moduleState == ModuleState.OK && hasAcceptedAngle && !angleAnchorStale;
    }

    public ModuleState getModuleState() {
        return moduleState;
    }

    public String getModuleName() {
        return moduleName;
    }

    public double getCurrentAngleRad() {
        refreshAngle();
        return currentAngleRad;
    }

    public double getTargetAngleRad() {
        return targetAngleRad;
    }

    public double getTurningErrorRad() {
        return turningErrorRad;
    }

    public double getTurningOutput() {
        return turningOutput;
    }

    public double getDriveOutput() {
        return driveOutput;
    }

    public double getTargetSpeedMps() {
        return targetSpeedMps;
    }

    public double getLastVoltage() {
        return lastVoltage;
    }

    public double getSavedForwardOffsetRad() {
        return savedForwardOffsetRad;
    }

    public double getRawWheelAngleRad() {
        return voltageToRawWheelAngleRad(absoluteEncoder.getVoltage());
    }

    public double getDriveVelocityMetersPerSecond() {
        return driveMotor.getVelocity() * ModuleConstants.kDriveTicksToMeters;
    }

    public int getInvalidSampleCount() {
        return invalidSampleCount;
    }

    private double loadSavedForwardOffset() {
        return offsetPreferences.getFloat(offsetPreferenceKey, (float) fallbackOffsetRad);
    }

    private double voltageToRawWheelAngleRad(double voltage) {
        double sensorFraction = voltage / ModuleConstants.kAnalogEncoderRangeVolts;
        sensorFraction = SwerveMath.clamp(sensorFraction, 0.0, 1.0);
        double rawServoAngle = sensorFraction * 2.0 * Math.PI;
        if (analogReversed) {
            rawServoAngle = -rawServoAngle;
        }
        return SwerveMath.normalizeRadians(rawServoAngle / ModuleConstants.kServoTurnsPerWheelTurn);
    }

    private double voltageToCalibratedAngleRad(double voltage) {
        return SwerveMath.normalizeRadians(voltageToRawWheelAngleRad(voltage) - savedForwardOffsetRad);
    }

    private void acceptAngleWithoutSpikeCheck(double newAngle) {
        lastValidAngleRad = newAngle;
        currentAngleRad = newAngle;
        hasAcceptedAngle = true;
        angleAnchorStale = false;
        invalidSampleCount = 0;

        if (moduleState == ModuleState.FAULT) {
            validRecoveryCount = 1;
            if (validRecoveryCount >= ModuleConstants.kAnalogInvalidSampleThreshold) {
                moduleState = ModuleState.OK;
                validRecoveryCount = 0;
                turningPid.reset();
                drivePid.reset();
            }
        } else {
            moduleState = ModuleState.OK;
            validRecoveryCount = 0;
        }
    }

    private void acceptAnchoredAngle(double newAngle) {
        lastValidAngleRad = newAngle;
        currentAngleRad = newAngle;
        invalidSampleCount = 0;

        if (moduleState == ModuleState.FAULT) {
            validRecoveryCount++;
            if (validRecoveryCount >= ModuleConstants.kAnalogInvalidSampleThreshold) {
                moduleState = ModuleState.OK;
                validRecoveryCount = 0;
                turningPid.reset();
                drivePid.reset();
            }
        } else {
            moduleState = ModuleState.OK;
            validRecoveryCount = 0;
        }
    }

    private void rejectInvalidSample() {
        if (!hasAcceptedAngle) {
            moduleState = ModuleState.WAITING_FOR_FIRST_VALID_READ;
            forceOutputsZero();
            return;
        }

        invalidSampleCount++;
        validRecoveryCount = 0;
        if (moduleState == ModuleState.FAULT
                || invalidSampleCount >= ModuleConstants.kAnalogInvalidSampleThreshold) {
            moduleState = ModuleState.FAULT;
            markAnchorStale();
            forceOutputsZero();
        }
    }

    private void markAnchorStale() {
        angleAnchorStale = true;
        validRecoveryCount = 0;
        turningPid.reset();
        drivePid.reset();
    }

    private void updateTurningOutput(double maxOutput) {
        turningErrorRad = SwerveMath.angleDifferenceRad(targetAngleRad, currentAngleRad);
        if (Math.abs(turningErrorRad) <= ModuleConstants.kTurnDeadbandRad) {
            turningOutput = 0.0;
            turningPid.reset();
        } else {
            turningOutput = SwerveMath.clamp(
                    turningPid.calculateFromError(turningErrorRad),
                    -maxOutput,
                    maxOutput);
        }
        turningServo.setPower(turningOutput);
    }

    private void updateDriveOutput() {
        if (Math.abs(targetSpeedMps) < 0.001) {
            driveOutput = 0.0;
        } else if (ModuleConstants.kEnableDrivePID) {
            double speedError = targetSpeedMps - getDriveVelocityMetersPerSecond();
            double openLoop = targetSpeedMps / DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
            driveOutput = openLoop + drivePid.calculateFromError(speedError);
        } else {
            driveOutput = targetSpeedMps / DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
        }
        driveOutput = SwerveMath.clamp(driveOutput, -1.0, 1.0);
        driveMotor.setPower(driveOutput);
    }

    private void forceOutputsZero() {
        turningOutput = 0.0;
        driveOutput = 0.0;
        turningServo.setPower(0.0);
        driveMotor.setPower(0.0);
    }
}
