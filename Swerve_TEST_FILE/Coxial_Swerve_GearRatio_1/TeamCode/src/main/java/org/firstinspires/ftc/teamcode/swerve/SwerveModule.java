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
import org.firstinspires.ftc.teamcode.SwerveTuning;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Rotation2d;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SimplePidController;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveMath;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveModuleState;

public class SwerveModule {
    // ===== Module fault state =====

    // WAITING：還沒有任何一次有效 encoder 讀值，因此 drive/turn 都不允許輸出。
    // OK：encoder 讀值有效，可以正常轉向與驅動。
    // FAULT：曾經正常，但後來連續讀到無效 encoder；drive/turn 都會被鎖 0。
    public enum ModuleState {
        WAITING_FOR_FIRST_VALID_READ,
        OK,
        FAULT
    }

    // ===== Hardware references =====

    private final String moduleName;
    private final DcMotorEx driveMotor;
    private final CRServo turningServo;
    private final AnalogInput absoluteEncoder;

    // ===== Calibration / configuration =====

    private final boolean analogReversed;
    private final double analogMinVolts;
    private final double analogMaxVolts;
    private final double fallbackOffsetRad;
    private final String offsetPreferenceKey;
    private final SharedPreferences offsetPreferences;

    // ===== Controllers =====

    private final SimplePidController turningPid;
    private final SimplePidController drivePid;

    // ===== Encoder health and angle state =====

    // savedForwardOffsetRad 是「機械輪子直走時，absolute encoder 讀到的角度」。
    // 這個值存在 SharedPreferences，所以重新開機後仍然保留。
    private ModuleState moduleState = ModuleState.WAITING_FOR_FIRST_VALID_READ;
    private double savedForwardOffsetRad;
    private double lastValidAngleRad;
    private double currentAngleRad;
    private double lastRawWheelAngleRad;
    private double lastVoltage;
    private int invalidSampleCount;
    private int validRecoveryCount;
    private boolean hasAcceptedAngle;
    private boolean angleAnchorStale;

    // ===== Command / output state =====

    private double targetAngleRad;
    private double targetSpeedMps;
    private double turningErrorRad;
    private double turningOutput;
    private double driveOutput;

    public SwerveModule(HardwareMap hardwareMap,
                        String moduleName,
                        String driveMotorName,
                        String turningServoName,
                        String absoluteEncoderName,
                        boolean driveReversed,
                        boolean turningServoReversed,
                        boolean analogReversed,
                        double analogMinVolts,
                        double analogMaxVolts,
                        double fallbackOffsetRad,
                        String offsetPreferenceKey) {
        this.moduleName = moduleName;
        this.analogReversed = analogReversed;
        if (!Double.isFinite(analogMinVolts)
                || !Double.isFinite(analogMaxVolts)
                || analogMinVolts < 0.0
                || analogMaxVolts > ModuleConstants.kAnalogEncoderRangeVolts
                || analogMaxVolts <= analogMinVolts) {
            throw new IllegalArgumentException(
                    "Invalid analog min/max for " + moduleName + ": "
                            + analogMinVolts + "V to " + analogMaxVolts + "V");
        }
        this.analogMinVolts = analogMinVolts;
        this.analogMaxVolts = analogMaxVolts;
        this.fallbackOffsetRad = fallbackOffsetRad;
        this.offsetPreferenceKey = offsetPreferenceKey;
        // 讀取場上校正過的 forward offset；如果還沒校正，就使用 Constants fallback。
        offsetPreferences = hardwareMap.appContext.getSharedPreferences(
                CalibrationConstants.kPrefsName, Context.MODE_PRIVATE);
        savedForwardOffsetRad = loadSavedForwardOffset();

        // Drive motor 使用 DcMotorEx，encoder 用來估算輪速。
        driveMotor = hardwareMap.get(DcMotorEx.class, driveMotorName);
        driveMotor.setDirection(driveReversed
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        driveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        driveMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        driveMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Turning 使用 Axon Mini Servo 的 continuous mode，因此用 CRServo 控制 power。
        turningServo = hardwareMap.get(CRServo.class, turningServoName);
        turningServo.setDirection(turningServoReversed
                ? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);

        // Absolute encoder 是輪角的主要來源；上電後應該能直接讀目前角度。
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

    // ===== Encoder refresh and calibration =====

    public boolean refreshAngle() {
        // 這個函式只負責讀 encoder、驗證讀值、更新目前角度與 fault state。
        // 它不會重新讀 offset，也不會歸零 IMU。
        double voltage;
        double rawWheelAngle;
        double newAngle;
        try {
            voltage = absoluteEncoder.getVoltage();
            lastVoltage = voltage;
            if (!Double.isFinite(voltage)) {
                rejectInvalidSample();
                return false;
            }
            // 電壓超出合理範圍，通常代表接線/類比讀值異常。
            if (!isValidEncoderVoltage(voltage)) {
                rejectInvalidSample();
                return false;
            }
            // Keep the raw angle in the same accepted sample as the
            // calibrated angle. Diagnostics must not perform a second direct
            // AnalogInput read after the health checks above.
            rawWheelAngle = voltageToRawWheelAngleRad(voltage);
            newAngle = SwerveMath.normalizeRadians(rawWheelAngle - savedForwardOffsetRad);
        } catch (RuntimeException e) {
            rejectInvalidSample();
            return false;
        }

        // 第一次有效讀值，或 FAULT/reload 後的第一次有效讀值，不做 spike check。
        // 否則 lastValidAngle 可能是舊 anchor，會把正常角度誤判成尖峰。
        if (!hasAcceptedAngle || angleAnchorStale) {
            lastRawWheelAngleRad = rawWheelAngle;
            acceptAngleWithoutSpikeCheck(newAngle);
            return true;
        }

        // spike check 必須使用 wrap-aware angle difference。
        // 例如 178 度到 -178 度應該算 4 度，不是 356 度。
        double delta = Math.abs(SwerveMath.angleDifferenceRad(newAngle, lastValidAngleRad));
        if (delta > ModuleConstants.kAnalogMaxDeltaRadPerLoop) {
            rejectInvalidSample();
            return false;
        }

        lastRawWheelAngleRad = rawWheelAngle;
        acceptAnchoredAngle(newAngle);
        return true;
    }

    public void reloadCalibration() {
        // 重新讀取 offset 後，舊 angle anchor 已經不能直接拿來做 spike check。
        // 所以下一筆電壓有效讀值會被當成新的 anchor。
        savedForwardOffsetRad = loadSavedForwardOffset();
        markAnchorStale();
        forceOutputsZero();
    }

    /**
     * 校正用：把「目前物理輪角」存成直走方向 offset。
     * 使用前必須先把四顆輪子手動對正直走。
     *
     * @return true 代表已存檔；false 代表這次讀值無效、沒有存（呼叫端要提示使用者）。
     */
    public boolean saveCurrentPositionAsForward() {
        double voltage;
        try {
            voltage = absoluteEncoder.getVoltage();
        } catch (RuntimeException e) {
            rejectInvalidSample();
            return false;
        }
        if (!isValidEncoderVoltage(voltage)) {
            rejectInvalidSample();
            return false;
        }
        double rawWheelAngle = voltageToRawWheelAngleRad(voltage);
        savedForwardOffsetRad = SwerveMath.normalizeRadians(rawWheelAngle);
        offsetPreferences.edit()
                .putFloat(offsetPreferenceKey, (float) savedForwardOffsetRad)
                .apply();
        markAnchorStale();
        forceOutputsZero();
        return true;
    }

    public void clearSavedOffset() {
        offsetPreferences.edit().remove(offsetPreferenceKey).apply();
        savedForwardOffsetRad = fallbackOffsetRad;
        markAnchorStale();
        forceOutputsZero();
    }

    // ===== Module command methods =====

    public void setDesiredState(SwerveModuleState desiredState) {
        setDesiredState(desiredState, false);
    }

    public void setDesiredState(SwerveModuleState desiredState, boolean initMode) {
        // The owning subsystem refreshes all modules once before issuing a
        // command. Do not read the encoder again here: repeated reads would
        // make one loop count as several fault/recovery samples.
        if (!isSafeToCommand()) {
            // 沒有可靠角度時，不能讓 drive motor 照搖桿輸出，否則輪子可能用錯角度拖車。
            forceOutputsZero();
            return;
        }

        // FRC-style optimize：如果轉超過 90 度比較遠，就把輪子目標角加 180 度，
        // 同時 drive 速度反向，讓 module 走最短轉向路徑。
        SwerveModuleState optimized = SwerveModuleState.optimize(
                desiredState, Rotation2d.fromRadians(currentAngleRad));
        targetAngleRad = optimized.angle.getRadians();
        targetSpeedMps = optimized.speedMetersPerSecond;

        // Init 對齊用 turnInitMaxOutputPercent，一般駕駛用 turnMaxOutputPercent。
        updateTurningOutput(turnMaxOutputScale(initMode));

        if (initMode) {
            // Init alignment 只允許轉向，不允許 drive motor 出力。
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
        // 只控制轉向角，不讓 drive motor 出力。X-lock 和 init alignment 會用到。
        // The owning subsystem or diagnostic OpMode refreshes before calling.
        if (!isSafeToCommand()) {
            forceOutputsZero();
            return;
        }
        this.targetAngleRad = SwerveMath.normalizeRadians(targetAngleRad);
        targetSpeedMps = 0.0;
        driveOutput = 0.0;
        driveMotor.setPower(0.0);
        updateTurningOutput(turnMaxOutputScale(initMode));
    }

    public void stop() {
        forceOutputsZero();
    }

    public void stopDriveOnly() {
        driveOutput = 0.0;
        driveMotor.setPower(0.0);
    }

    // ===== Public state accessors =====

    public SwerveModuleState getState() {
        // 回報最近一次 periodic() 讀到的 module 狀態，避免 telemetry
        // 在同一個控制迴圈重複讀 encoder 並改變 fault 計數。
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
        // Encoder 只在 periodic() 刷新；getter 只讀快取。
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
        // Return the cached, health-checked sample from refreshAngle(). A
        // getter must not bypass spike rejection or consume another sample in
        // the same control loop.
        return lastRawWheelAngleRad;
    }

    /**
     * Reads a raw angle for a hand-turn diagnostic. This deliberately does not
     * update the control-loop fault state because the gear-ratio/direction
     * tests may be turned faster than the runtime spike limit. It is never used
     * to command a motor or servo.
     */
    public double readRawWheelAngleForDiagnostic() {
        try {
            double voltage = absoluteEncoder.getVoltage();
            if (isValidEncoderVoltage(voltage)) {
                double rawAngle = voltageToRawWheelAngleRad(voltage);
                if (Double.isFinite(rawAngle)) {
                    return rawAngle;
                }
            }
        } catch (RuntimeException ignored) {
            // Keep the last accepted diagnostic value when a read is unavailable.
        }
        return lastRawWheelAngleRad;
    }

    public double getDriveVelocityMetersPerSecond() {
        return driveMotor.getVelocity() * ModuleConstants.kDriveTicksToMeters;
    }

    public int getInvalidSampleCount() {
        return invalidSampleCount;
    }

    // ===== Angle conversion helpers =====

    private double loadSavedForwardOffset() {
        return offsetPreferences.getFloat(offsetPreferenceKey, (float) fallbackOffsetRad);
    }

    private boolean isValidEncoderVoltage(double voltage) {
        double margin = ModuleConstants.kAnalogVoltageValidityMarginVolts;
        return Double.isFinite(voltage)
                && voltage >= analogMinVolts - margin
                && voltage <= analogMaxVolts + margin;
    }

    private double voltageToRawWheelAngleRad(double voltage) {
        // 每顆 encoder 用自己的校正 min/max 對應 0 到 360 度。
        // Gear Ratio 1：servo/encoder 角度和 wheel steering angle 是 1:1。
        double sensorFraction = (voltage - analogMinVolts)
                / (analogMaxVolts - analogMinVolts);
        sensorFraction = SwerveMath.clamp(sensorFraction, 0.0, 1.0);
        double rawServoAngle = sensorFraction * 2.0 * Math.PI;
        if (analogReversed) {
            rawServoAngle = -rawServoAngle;
        }
        return SwerveMath.normalizeRadians(rawServoAngle / ModuleConstants.kServoTurnsPerWheelTurn);
    }

    private double voltageToCalibratedAngleRad(double voltage) {
        // calibrated angle = raw wheel angle - forward offset。
        // 這樣「機械直走方向」會被定義成 0 度。
        return SwerveMath.normalizeRadians(voltageToRawWheelAngleRad(voltage) - savedForwardOffsetRad);
    }

    // ===== Encoder fault / recovery state machine =====

    private void acceptAngleWithoutSpikeCheck(double newAngle) {
        // 用於第一次讀值、FAULT 復原第一筆、reloadCalibration 後第一筆。
        // 目的：重新建立可信任的 angle anchor。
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
        // 一般正常讀值：已通過電壓檢查與 spike check，可以更新 lastValidAngle。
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
            // 還沒成功讀過任何角度時，只保持 WAITING，不轉成 FAULT。
            // 這樣開機時 encoder 慢一點回應，不會直接鎖成故障。
            moduleState = ModuleState.WAITING_FOR_FIRST_VALID_READ;
            forceOutputsZero();
            return;
        }

        invalidSampleCount++;
        validRecoveryCount = 0;
        if (moduleState == ModuleState.FAULT
                || invalidSampleCount >= ModuleConstants.kAnalogInvalidSampleThreshold) {
            // 進入 FAULT 後，anchor 變成 stale。
            // 復原時第一筆有效電壓會被接受成新 anchor，不跟舊角度比較。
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

    // ===== Motor output helpers =====

    private static double turnMaxOutputScale(boolean initMode) {
        // 轉向 servo 上限：全速的幾 %（Panels: turnMaxOutputPercent / turnInitMaxOutputPercent）。
        return SwerveMath.percentToScale(initMode ? SwerveTuning.turnInitMaxOutputPercent
                : SwerveTuning.turnMaxOutputPercent);
    }

    private void updateTurningOutput(double maxOutput) {
        // 每圈重新讀 SwerveTuning，讓 Panels 上改 PID 後可以即時生效。
        turningPid.setGains(
                SwerveTuning.turnP,
                SwerveTuning.turnI,
                SwerveTuning.turnD,
                SwerveTuning.turnIntegralMin,
                SwerveTuning.turnIntegralMax);
        turningErrorRad = SwerveMath.angleDifferenceRad(targetAngleRad, currentAngleRad);
        double deadbandDeg = Double.isFinite(SwerveTuning.turnDeadbandDeg)
                ? Math.max(0.0, SwerveTuning.turnDeadbandDeg) : 0.0;
        double safeMaxOutput = Double.isFinite(maxOutput)
                ? SwerveMath.clamp(maxOutput, 0.0, 1.0) : 0.0;
        if (safeMaxOutput <= 0.0
                || Math.abs(turningErrorRad) <= Math.toRadians(deadbandDeg)) {
            // 進入 deadband：停止輸出並清掉 integral，避免小誤差附近積分累積造成抖動。
            turningOutput = 0.0;
            turningPid.reset();
        } else {
            double staticOutput = Double.isFinite(SwerveTuning.turnStaticOutput)
                    ? Math.max(0.0, SwerveTuning.turnStaticOutput) : 0.0;
            // PID + 靜摩擦前饋：小誤差時 P 輸出太小推不動 servo，會卡在幾度誤差，
            // 之後 I 慢慢累積再一次衝過頭 → 看起來就是輪子抖、車子走斜。
            double pidOutput = turningPid.calculateFromError(turningErrorRad)
                    + Math.signum(turningErrorRad) * staticOutput;
            turningOutput = Double.isFinite(pidOutput)
                    ? SwerveMath.clamp(pidOutput, -safeMaxOutput, safeMaxOutput)
                    : 0.0;
        }
        turningServo.setPower(turningOutput);
    }

    private void updateDriveOutput() {
        // v1 預設 open-loop drive：目標速度除以最大速度，轉成 -1 到 1 power。
        // 如果之後需要速度閉環，再打開 SwerveTuning.enableDrivePID。
        //
        // Cosine compensation：輪子還沒轉到目標角時，只輸出「投影在目標方向上」的速度。
        // 誤差 0 度 = 全速；誤差 60 度 = 一半；誤差 90 度 = 0。
        // optimize() 已保證 |誤差| <= 90 度，所以 cos 不會是負值；仍用 max(0, …) 保險。
        // turningErrorRad 是 updateTurningOutput() 在同一圈剛算好的值。
        double driveSpeedMps = targetSpeedMps;
        if (SwerveTuning.enableCosineCompensation && Double.isFinite(turningErrorRad)) {
            driveSpeedMps *= Math.max(0.0, Math.cos(turningErrorRad));
        }
        if (Math.abs(driveSpeedMps) < ModuleConstants.kDriveStopSpeedThresholdMps) {
            driveOutput = 0.0;
        } else if (SwerveTuning.enableDrivePID) {
            drivePid.setGains(SwerveTuning.driveP, SwerveTuning.driveI, SwerveTuning.driveD,
                    -1.0, 1.0);
            double speedError = driveSpeedMps - getDriveVelocityMetersPerSecond();
            double openLoop = driveSpeedMps / DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
            driveOutput = openLoop + drivePid.calculateFromError(speedError);
        } else {
            driveOutput = driveSpeedMps / DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
        }
        // 唯一的 drive 限速公式：power × (driveMaxOutputPercent / 100)。
        driveOutput = Double.isFinite(driveOutput)
                ? SwerveMath.clamp(driveOutput, -1.0, 1.0)
                        * SwerveMath.percentToScale(SwerveTuning.driveMaxOutputPercent)
                : 0.0;
        driveMotor.setPower(driveOutput);
    }

    private void forceOutputsZero() {
        // 安全停機：任何 WAITING/FAULT 或 stop 都會同時關閉 turning 與 drive。
        turningOutput = 0.0;
        driveOutput = 0.0;
        turningServo.setPower(0.0);
        driveMotor.setPower(0.0);
    }
}
