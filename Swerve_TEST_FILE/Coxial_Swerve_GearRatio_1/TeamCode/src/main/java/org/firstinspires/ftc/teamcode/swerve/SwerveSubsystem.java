package org.firstinspires.ftc.teamcode.swerve;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants.CalibrationConstants;
import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.PidfGains;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Rotation2d;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveModuleState;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Translation2d;

public class SwerveSubsystem {
    // ===== Module 與感測器狀態 =====
    // 四顆 module 的順序固定為 FL、FR、BL、BR。
    // 這個順序必須和 kinematics 輸出的 moduleStates 順序完全一致。
    private final SwerveModule frontLeft;
    private final SwerveModule frontRight;
    private final SwerveModule backLeft;
    private final SwerveModule backRight;
    private final SwerveModule[] modules;
    private final SwerveDriveKinematics kinematics;
    private final IMU imu;
    private double headingOffsetDeg;
    private ChassisSpeeds lastCommandedChassisSpeeds = new ChassisSpeeds();

    public SwerveSubsystem(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    /**
     * Creates the drivetrain and optionally initializes the Control Hub IMU.
     * Autonomous modes using Pinpoint can disable the second IMU because their
     * field heading comes from Localization instead.
     */
    public SwerveSubsystem(HardwareMap hardwareMap, boolean useControlHubImu) {
        validateDriveConfiguration();
        // ===== Module 初始化 =====
        // 建立四顆 module：每顆 module 都有 drive motor、turning CRServo、absolute encoder。
        frontLeft = createModule(
                hardwareMap,
                SwervePod.FL,
                DriveConstants.kFrontLeftDriveMotorName,
                DriveConstants.kFrontLeftTurningServoName,
                DriveConstants.kFrontLeftAbsoluteEncoderName,
                DriveConstants.kFrontLeftDriveReversed,
                DriveConstants.kFrontLeftTurningServoReversed,
                DriveConstants.kFrontLeftAnalogReversed,
                DriveConstants.kFrontLeftAnalogMinVolts,
                DriveConstants.kFrontLeftAnalogMaxVolts,
                DriveConstants.kFrontLeftFallbackOffsetDeg,  // deg，SwerveModule 內換成 rad
                CalibrationConstants.kFrontLeftOffsetKey);
        frontRight = createModule(
                hardwareMap,
                SwervePod.FR,
                DriveConstants.kFrontRightDriveMotorName,
                DriveConstants.kFrontRightTurningServoName,
                DriveConstants.kFrontRightAbsoluteEncoderName,
                DriveConstants.kFrontRightDriveReversed,
                DriveConstants.kFrontRightTurningServoReversed,
                DriveConstants.kFrontRightAnalogReversed,
                DriveConstants.kFrontRightAnalogMinVolts,
                DriveConstants.kFrontRightAnalogMaxVolts,
                DriveConstants.kFrontRightFallbackOffsetDeg,  // deg，SwerveModule 內換成 rad
                CalibrationConstants.kFrontRightOffsetKey);
        backLeft = createModule(
                hardwareMap,
                SwervePod.BL,
                DriveConstants.kBackLeftDriveMotorName,
                DriveConstants.kBackLeftTurningServoName,
                DriveConstants.kBackLeftAbsoluteEncoderName,
                DriveConstants.kBackLeftDriveReversed,
                DriveConstants.kBackLeftTurningServoReversed,
                DriveConstants.kBackLeftAnalogReversed,
                DriveConstants.kBackLeftAnalogMinVolts,
                DriveConstants.kBackLeftAnalogMaxVolts,
                DriveConstants.kBackLeftFallbackOffsetDeg,  // deg，SwerveModule 內換成 rad
                CalibrationConstants.kBackLeftOffsetKey);
        backRight = createModule(
                hardwareMap,
                SwervePod.BR,
                DriveConstants.kBackRightDriveMotorName,
                DriveConstants.kBackRightTurningServoName,
                DriveConstants.kBackRightAbsoluteEncoderName,
                DriveConstants.kBackRightDriveReversed,
                DriveConstants.kBackRightTurningServoReversed,
                DriveConstants.kBackRightAnalogReversed,
                DriveConstants.kBackRightAnalogMinVolts,
                DriveConstants.kBackRightAnalogMaxVolts,
                DriveConstants.kBackRightFallbackOffsetDeg,  // deg，SwerveModule 內換成 rad
                CalibrationConstants.kBackRightOffsetKey);

        // 迴圈化呼叫時維持原本手寫順序：frontLeft、frontRight、backLeft、backRight。
        modules = new SwerveModule[] {frontLeft, frontRight, backLeft, backRight};

        // ===== Kinematics 初始化 =====
        // module 位置以機器人中心為原點：
        // +X = 前方，+Y = 左方。這會影響純旋轉時四顆輪子的目標角度。
        kinematics = new SwerveDriveKinematics(
                new Translation2d(DriveConstants.kWheelBaseMeters / 2.0,    // FL：前、左
                        DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(DriveConstants.kWheelBaseMeters / 2.0,    // FR：前、右
                        -DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(-DriveConstants.kWheelBaseMeters / 2.0,   // BL：後、左
                        DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(-DriveConstants.kWheelBaseMeters / 2.0,   // BR：後、右
                        -DriveConstants.kTrackWidthMeters / 2.0));

        // ===== IMU 初始化 =====
        // Control Hub 內建 IMU。Logo/USB 方向要符合機器人實際安裝方向。
        if (useControlHubImu) {
            imu = hardwareMap.get(IMU.class, DriveConstants.kImuName);
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    DriveConstants.kImuLogoFacingDirection,
                    DriveConstants.kImuUsbFacingDirection)));
        } else {
            imu = null;
        }
    }

    // ===== 每圈更新與 heading =====

    public void periodic() {
        // 每圈刷新四顆 module 的 absolute encoder 與 fault 狀態。
        // 這裡不直接下達 drive 指令，只更新感測器狀態。
        for (SwerveModule module : modules) {
            module.refreshAngle();
        }
    }

    public boolean isControlHubImuEnabled() {
        return imu != null;
    }

    public void zeroHeading() {
        // 不重設 IMU 硬體本身，只記住目前角度當作新的 0 度。
        requireControlHubImu();
        headingOffsetDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    public double getHeading() {
        // 回傳以 zeroHeading() 為基準的 heading，範圍約為 -180 到 +180 度。
        requireControlHubImu();
        double raw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        return Math.IEEEremainder(raw - headingOffsetDeg, 360.0);
    }

    public Rotation2d getRotation2d() {
        return Rotation2d.fromDegrees(getHeading());
    }

    // ===== Drive 指令 =====

    public void drive(double xSpeedMetersPerSecond, double ySpeedMetersPerSecond,
                      double rotationRadiansPerSecond, boolean fieldOriented) {
        if (fieldOriented) {
            driveFieldRelative(
                    xSpeedMetersPerSecond,
                    ySpeedMetersPerSecond,
                    rotationRadiansPerSecond,
                    getRotation2d());
        } else {
            driveRobotRelative(
                    xSpeedMetersPerSecond,
                    ySpeedMetersPerSecond,
                    rotationRadiansPerSecond);
        }
    }

    /** Drive using velocities expressed in the robot frame. */
    public void driveRobotRelative(double vxMetersPerSecond,
                                   double vyMetersPerSecond,
                                   double omegaRadiansPerSecond) {
        ChassisSpeeds command = new ChassisSpeeds(
                vxMetersPerSecond, vyMetersPerSecond, omegaRadiansPerSecond);
        lastCommandedChassisSpeeds = command;
        setModuleStates(kinematics.toSwerveModuleStates(command));
    }

    /**
     * Drive using field-frame velocities and an explicitly supplied heading.
     * Autonomous code should pass its Localization heading here so it does not
     * silently mix the Pinpoint IMU with the Control Hub IMU.
     */
    public void driveFieldRelative(double vxMetersPerSecond,
                                   double vyMetersPerSecond,
                                   double omegaRadiansPerSecond,
                                   Rotation2d heading) {
        if (heading == null) {
            throw new IllegalArgumentException("Field-relative drive requires a heading");
        }
        ChassisSpeeds command = ChassisSpeeds.fromFieldRelativeSpeeds(
                vxMetersPerSecond,
                vyMetersPerSecond,
                omegaRadiansPerSecond,
                heading);
        lastCommandedChassisSpeeds = command;
        setModuleStates(kinematics.toSwerveModuleStates(command));
    }

    public void setModuleStates(SwerveModuleState[] states) {
        if (states == null || states.length != modules.length) {
            throw new IllegalArgumentException("Expected one state for each swerve module");
        }

        // Copy caller-owned state objects before normalization.  The follower can
        // safely reuse its command array on the next loop without having its
        // values changed by this subsystem.
        SwerveModuleState[] commandStates = new SwerveModuleState[states.length];
        for (int i = 0; i < states.length; i++) {
            if (states[i] == null || states[i].angle == null
                    || !Double.isFinite(states[i].speedMetersPerSecond)
                    || !Double.isFinite(states[i].angle.getRadians())) {
                throw new IllegalArgumentException("Swerve module state must be finite");
            }
            commandStates[i] = new SwerveModuleState(
                    states[i].speedMetersPerSecond,
                    Rotation2d.fromRadians(states[i].angle.getRadians()));
        }
        SwerveDriveKinematics.normalizeWheelSpeeds(
                commandStates, DriveConstants.kPhysicalMaxSpeedMetersPerSecond);

        // A zero joystick command should hold the current wheel angles. Sending
        // atan2(0, 0) as a new 0-degree target makes every module turn after
        // the robot stops, which adds a discontinuity before the next input.
        boolean holdWheelAngles = true;
        for (SwerveModuleState state : commandStates) {
            if (Math.abs(state.speedMetersPerSecond)
                    > ModuleConstants.kDriveStopSpeedThresholdMps) {
                holdWheelAngles = false;
                break;
            }
        }
        if (holdWheelAngles) {
            for (int i = 0; i < commandStates.length; i++) {
                commandStates[i].angle = Rotation2d.fromRadians(
                        modules[i].getCurrentAngleRad());
            }
        }

        // A single steering encoder fault makes the whole wheel-state command
        // unsafe.  Stopping only the failed module would leave the other three
        // wheels pushing the chassis with an unknown force direction.
        if (!isReadyForCommand()) {
            stopModules();
            return;
        }

        lastCommandedChassisSpeeds = kinematics.toChassisSpeeds(commandStates);

        for (int i = 0; i < modules.length; i++) {
            modules[i].setDesiredState(commandStates[i]);
        }
    }

    public void alignAllModulesToZero() {
        // Init 使用：四顆輪子只做轉向對 0 度，drive motor 不出力。
        for (SwerveModule module : modules) {
            module.alignToZeroForInit();
        }
    }

    public void setXLockPose() {
        // X-Lock：四顆輪子交叉擺放，讓機器人比較不容易被外力推動。
        if (!isReadyForCommand()) {
            stopModules();
            return;
        }
        frontLeft.alignTurningOnly(Math.toRadians(45.0), false);
        frontRight.alignTurningOnly(Math.toRadians(-45.0), false);
        backLeft.alignTurningOnly(Math.toRadians(-45.0), false);
        backRight.alignTurningOnly(Math.toRadians(45.0), false);
    }

    // ===== 安全停機與校正 =====

    public void stopModules() {
        lastCommandedChassisSpeeds = new ChassisSpeeds();
        for (SwerveModule module : modules) {
            module.stop();
        }
    }

    public void stopDriveMotorsOnly() {
        lastCommandedChassisSpeeds = new ChassisSpeeds();
        for (SwerveModule module : modules) {
            module.stopDriveOnly();
        }
    }

    /** True when any module is waiting for or has lost a valid steering angle. */
    public boolean hasModuleFault() {
        for (SwerveModule module : modules) {
            if (module.getModuleState() != SwerveModule.ModuleState.OK) {
                return true;
            }
        }
        return false;
    }

    /** True when every module can safely accept a drive command. */
    public boolean isReadyForCommand() {
        for (SwerveModule module : modules) {
            if (!module.isSafeToCommand()) {
                return false;
            }
        }
        return true;
    }

    /** Snapshot of measured module states in FL, FR, BL, BR order. */
    public SwerveModuleState[] getModuleStates() {
        SwerveModuleState[] states = new SwerveModuleState[modules.length];
        for (int i = 0; i < modules.length; i++) {
            states[i] = modules[i].getState();
        }
        return states;
    }

    /** Most recent chassis command in robot coordinates. */
    public ChassisSpeeds getLastCommandedChassisSpeeds() {
        return lastCommandedChassisSpeeds;
    }

    public void reloadCalibration() {
        // 重新讀 offset：Saved Preferences 有值就用，找不到 key 改用 Constants。通常對應 TeleOp 的 B 鍵。
        for (SwerveModule module : modules) {
            module.reloadCalibration();
        }
    }

    // ===== Public accessors =====

    public SwerveModule getFrontLeft() {
        return frontLeft;
    }

    public SwerveModule getFrontRight() {
        return frontRight;
    }

    public SwerveModule getBackLeft() {
        return backLeft;
    }

    public SwerveModule getBackRight() {
        return backRight;
    }

    public SwerveDriveKinematics getKinematics() {
        return kinematics;
    }

    private SwerveModule createModule(HardwareMap hardwareMap,
                                      SwervePod pod,
                                      String driveMotorName,
                                      String turningServoName,
                                      String absoluteEncoderName,
                                      boolean driveReversed,
                                      boolean turningServoReversed,
                                      boolean analogReversed,
                                      double analogMinVolts,
                                      double analogMaxVolts,
                                      double fallbackOffsetDeg,
                                      String offsetPreferenceKey) {
        return new SwerveModule(
                hardwareMap,
                pod,
                driveMotorName,
                turningServoName,
                absoluteEncoderName,
                driveReversed,
                turningServoReversed,
                analogReversed,
                analogMinVolts,
                analogMaxVolts,
                fallbackOffsetDeg,
                offsetPreferenceKey);
    }

    private void requireControlHubImu() {
        if (imu == null) {
            throw new IllegalStateException(
                    "Control Hub IMU is disabled; use Pinpoint heading for this autonomous mode");
        }
    }

    private static void validateDriveConfiguration() {
        if (!Double.isFinite(ModuleConstants.kWheelDiameterMeters)
                || ModuleConstants.kWheelDiameterMeters <= 0.0
                || !Double.isFinite(ModuleConstants.kDriveGearRatio)
                || ModuleConstants.kDriveGearRatio <= 0.0
                || !Double.isFinite(ModuleConstants.kDriveEncoderTicksPerMotorRev)
                || ModuleConstants.kDriveEncoderTicksPerMotorRev <= 0.0
                || !Double.isFinite(ModuleConstants.kAnalogEncoderRangeVolts)
                || ModuleConstants.kAnalogEncoderRangeVolts <= 0.0
                || !Double.isFinite(ModuleConstants.kServoTurnsPerWheelTurn)
                || ModuleConstants.kServoTurnsPerWheelTurn <= 0.0) {
            throw new IllegalArgumentException("Invalid drive encoder or steering gear configuration");
        }
        if (!Double.isFinite(DriveConstants.kWheelBaseMeters)
                || DriveConstants.kWheelBaseMeters <= 0.0
                || !Double.isFinite(DriveConstants.kTrackWidthMeters)
                || DriveConstants.kTrackWidthMeters <= 0.0
                || !Double.isFinite(DriveConstants.kPhysicalMaxSpeedMetersPerSecond)
                || DriveConstants.kPhysicalMaxSpeedMetersPerSecond <= 0.0
                || !Double.isFinite(DriveConstants.kTeleDriveMaxSpeedMetersPerSecond)
                || DriveConstants.kTeleDriveMaxSpeedMetersPerSecond <= 0.0
                || !Double.isFinite(DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond)
                || DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond <= 0.0
                || !Double.isFinite(DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond)
                || DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond < 0.0
                || !Double.isFinite(DriveConstants.kTeleDriveMaxAngularAccelerationUnitsPerSecond)
                || DriveConstants.kTeleDriveMaxAngularAccelerationUnitsPerSecond < 0.0) {
            throw new IllegalArgumentException("Invalid swerve geometry or speed configuration");
        }
        if (!Double.isFinite(ModuleConstants.kAnalogVoltageValidityMarginVolts)
                || ModuleConstants.kAnalogVoltageValidityMarginVolts < 0.0
                || ModuleConstants.kAnalogVoltageValidityMarginVolts
                        >= ModuleConstants.kAnalogEncoderRangeVolts
                || !Double.isFinite(ModuleConstants.kAnalogMaxDeltaRadPerLoop)
                || ModuleConstants.kAnalogMaxDeltaRadPerLoop <= 0.0
                || ModuleConstants.kAnalogInvalidSampleThreshold <= 0) {
            throw new IllegalArgumentException("Invalid analog encoder fault configuration");
        }
        // 每顆 pod 各自的轉向 PIDF（Constants 2-3 的開機預設值）
        for (SwervePod pod : SwervePod.values()) {
            if (!defaultTurnGains(pod).isValid()) {
                throw new IllegalArgumentException("Invalid turning PIDF configuration for " + pod);
            }
        }
        if (!isValidPercent(ModuleConstants.kTurnMaxOutputPercent)
                || !isValidPercent(ModuleConstants.kTurnInitMaxOutputPercent)
                || !isValidPercent(ModuleConstants.kDriveMaxOutputPercent)
                || !Double.isFinite(ModuleConstants.kTurnDeadbandRad)
                || ModuleConstants.kTurnDeadbandRad < 0.0
                || !Double.isFinite(ModuleConstants.kTurnIntegralMin)
                || !Double.isFinite(ModuleConstants.kTurnIntegralMax)
                || ModuleConstants.kTurnIntegralMin > ModuleConstants.kTurnIntegralMax
                || !Double.isFinite(ModuleConstants.kDriveP)
                || !Double.isFinite(ModuleConstants.kDriveI)
                || !Double.isFinite(ModuleConstants.kDriveD)
                || !Double.isFinite(ModuleConstants.kDriveStopSpeedThresholdMps)
                || ModuleConstants.kDriveStopSpeedThresholdMps < 0.0
                || ModuleConstants.kDriveStopSpeedThresholdMps
                        > DriveConstants.kPhysicalMaxSpeedMetersPerSecond) {
            throw new IllegalArgumentException("Invalid swerve PID configuration");
        }
    }

    private static PidfGains defaultTurnGains(SwervePod pod) {
        switch (pod) {
            case FR:
                return new PidfGains(DriveConstants.kFrontRightTurnP, DriveConstants.kFrontRightTurnI,
                        DriveConstants.kFrontRightTurnD, DriveConstants.kFrontRightTurnF);
            case BL:
                return new PidfGains(DriveConstants.kBackLeftTurnP, DriveConstants.kBackLeftTurnI,
                        DriveConstants.kBackLeftTurnD, DriveConstants.kBackLeftTurnF);
            case BR:
                return new PidfGains(DriveConstants.kBackRightTurnP, DriveConstants.kBackRightTurnI,
                        DriveConstants.kBackRightTurnD, DriveConstants.kBackRightTurnF);
            case FL:
            default:
                return new PidfGains(DriveConstants.kFrontLeftTurnP, DriveConstants.kFrontLeftTurnI,
                        DriveConstants.kFrontLeftTurnD, DriveConstants.kFrontLeftTurnF);
        }
    }

    private static boolean isValidPercent(double percent) {
        return Double.isFinite(percent) && percent >= 0.0 && percent <= 100.0;
    }
}
