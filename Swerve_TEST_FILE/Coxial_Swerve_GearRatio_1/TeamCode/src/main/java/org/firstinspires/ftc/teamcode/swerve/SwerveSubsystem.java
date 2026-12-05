package org.firstinspires.ftc.teamcode.swerve;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants.CalibrationConstants;
import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Constants.PinpointConstants;
import org.firstinspires.ftc.teamcode.swerve.localization.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Rotation2d;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveModuleState;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Translation2d;

public class SwerveSubsystem {
    /** Which sensor currently supplies the field-oriented heading. */
    public enum HeadingSource {
        /** GoBilda Pinpoint：有位置 (x, y) 也有角度。 */
        PINPOINT("Pinpoint", "pinpoint"),
        /** Control Hub 內建 IMU：只有角度，沒有位置。 */
        CONTROL_HUB_IMU("Control Hub IMU", "imu"),
        /** 沒有可用的陀螺儀：只能 Robot Mode。 */
        NONE("None", "none");

        private final String displayName;
        private final String telemetryKey;

        HeadingSource(String displayName, String telemetryKey) {
            this.displayName = displayName;
            this.telemetryKey = telemetryKey;
        }

        public String getDisplayName() {
            return displayName;
        }

        /** Prefix used for Panels graph keys, e.g. pinpoint.headingDeg / imu.headingDeg. */
        public String getTelemetryKey() {
            return telemetryKey;
        }
    }

    // ===== Module 與感測器狀態 =====
    // 四顆 module 的順序固定為 FL、FR、BL、BR。
    // 這個順序必須和 kinematics 輸出的 moduleStates 順序完全一致。
    private final SwerveModule frontLeft;
    private final SwerveModule frontRight;
    private final SwerveModule backLeft;
    private final SwerveModule backRight;
    private final SwerveModule[] modules;
    private final SwerveDriveKinematics kinematics;
    // ===== Heading 來源 =====
    // imu：kUsePinpoint=false 時是主要來源；Pinpoint 為主要來源時當作備援。
    // pinpointLocalizer：只有 kUsePinpoint=true 且偵測成功時才不是 null。
    private final IMU imu;
    private final PinpointLocalizer pinpointLocalizer;
    private HeadingSource headingSource;
    private String headingSourceReason;
    private boolean pinpointFallbackActive;
    private double imuHeadingOffsetDeg;
    private ChassisSpeeds lastCommandedChassisSpeeds = new ChassisSpeeds();

    public SwerveSubsystem(HardwareMap hardwareMap) {
        this(hardwareMap, true);
    }

    /**
     * Creates the drivetrain and optionally initializes a heading sensor.
     *
     * <p>When {@code useHeadingSensor} is true the heading source is chosen
     * automatically from {@link DriveConstants#kUsePinpoint}: Pinpoint when it
     * is enabled and detected, otherwise the Control Hub IMU.  Diagnostics that
     * never need a heading pass false so no sensor has to be configured.</p>
     */
    public SwerveSubsystem(HardwareMap hardwareMap, boolean useHeadingSensor) {
        validateDriveConfiguration();
        // ===== Module 初始化 =====
        // 建立四顆 module：每顆 module 都有 drive motor、turning CRServo、absolute encoder。
        frontLeft = createModule(
                hardwareMap,
                "FL",
                DriveConstants.kFrontLeftDriveMotorName,
                DriveConstants.kFrontLeftTurningServoName,
                DriveConstants.kFrontLeftAbsoluteEncoderName,
                DriveConstants.kFrontLeftDriveReversed,
                DriveConstants.kFrontLeftTurningServoReversed,
                DriveConstants.kFrontLeftAnalogReversed,
                DriveConstants.kFrontLeftAnalogMinVolts,
                DriveConstants.kFrontLeftAnalogMaxVolts,
                DriveConstants.kFrontLeftFallbackOffsetRad,
                CalibrationConstants.kFrontLeftOffsetKey);
        frontRight = createModule(
                hardwareMap,
                "FR",
                DriveConstants.kFrontRightDriveMotorName,
                DriveConstants.kFrontRightTurningServoName,
                DriveConstants.kFrontRightAbsoluteEncoderName,
                DriveConstants.kFrontRightDriveReversed,
                DriveConstants.kFrontRightTurningServoReversed,
                DriveConstants.kFrontRightAnalogReversed,
                DriveConstants.kFrontRightAnalogMinVolts,
                DriveConstants.kFrontRightAnalogMaxVolts,
                DriveConstants.kFrontRightFallbackOffsetRad,
                CalibrationConstants.kFrontRightOffsetKey);
        backLeft = createModule(
                hardwareMap,
                "BL",
                DriveConstants.kBackLeftDriveMotorName,
                DriveConstants.kBackLeftTurningServoName,
                DriveConstants.kBackLeftAbsoluteEncoderName,
                DriveConstants.kBackLeftDriveReversed,
                DriveConstants.kBackLeftTurningServoReversed,
                DriveConstants.kBackLeftAnalogReversed,
                DriveConstants.kBackLeftAnalogMinVolts,
                DriveConstants.kBackLeftAnalogMaxVolts,
                DriveConstants.kBackLeftFallbackOffsetRad,
                CalibrationConstants.kBackLeftOffsetKey);
        backRight = createModule(
                hardwareMap,
                "BR",
                DriveConstants.kBackRightDriveMotorName,
                DriveConstants.kBackRightTurningServoName,
                DriveConstants.kBackRightAbsoluteEncoderName,
                DriveConstants.kBackRightDriveReversed,
                DriveConstants.kBackRightTurningServoReversed,
                DriveConstants.kBackRightAnalogReversed,
                DriveConstants.kBackRightAnalogMinVolts,
                DriveConstants.kBackRightAnalogMaxVolts,
                DriveConstants.kBackRightFallbackOffsetRad,
                CalibrationConstants.kBackRightOffsetKey);

        // 迴圈化呼叫時維持原本手寫順序：frontLeft、frontRight、backLeft、backRight。
        modules = new SwerveModule[] {frontLeft, frontRight, backLeft, backRight};

        // ===== Kinematics 初始化 =====
        // module 位置以機器人中心為原點：
        // +X = 前方，+Y = 左方。這會影響純旋轉時四顆輪子的目標角度。
        kinematics = new SwerveDriveKinematics(
                new Translation2d(DriveConstants.kWheelBaseMeters / 2.0,
                        DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(DriveConstants.kWheelBaseMeters / 2.0,
                        -DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(-DriveConstants.kWheelBaseMeters / 2.0,
                        DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(-DriveConstants.kWheelBaseMeters / 2.0,
                        -DriveConstants.kTrackWidthMeters / 2.0));

        // ===== Heading 來源自動判斷 =====
        // kUsePinpoint=true：先偵測 Pinpoint，成功就用 Pinpoint；失敗自動退回 Control Hub IMU。
        // kUsePinpoint=false：只用 Control Hub IMU。
        // Pinpoint 為主時 IMU 仍會初始化當備援，行進中 Pinpoint 失效可以無縫切換。
        if (!useHeadingSensor) {
            pinpointLocalizer = null;
            imu = null;
            headingSource = HeadingSource.NONE;
            headingSourceReason = "Heading sensor disabled for this OpMode";
            return;
        }

        String pinpointProblem = null;
        PinpointLocalizer detectedPinpoint = null;
        if (DriveConstants.kUsePinpoint) {
            if (hardwareMap.tryGet(GoBildaPinpointDriver.class,
                    PinpointConstants.kHardwareName) == null) {
                pinpointProblem = "Pinpoint '" + PinpointConstants.kHardwareName
                        + "' not in robot config";
            } else {
                try {
                    detectedPinpoint = new PinpointLocalizer(hardwareMap);
                    detectedPinpoint.update();
                    if (!detectedPinpoint.isHealthy()) {
                        pinpointProblem = "Pinpoint not responding ("
                                + detectedPinpoint.getStatus() + ")";
                        detectedPinpoint = null;
                    }
                } catch (IllegalArgumentException e) {
                    // Constants 設錯（offset、yaw scalar 等）要直接報錯，不能默默換成 IMU。
                    throw e;
                } catch (RuntimeException e) {
                    pinpointProblem = "Pinpoint init failed (" + e.getClass().getSimpleName() + ")";
                    detectedPinpoint = null;
                }
            }
        }
        pinpointLocalizer = detectedPinpoint;
        imu = tryInitializeControlHubImu(hardwareMap);

        if (pinpointLocalizer != null) {
            headingSource = HeadingSource.PINPOINT;
            headingSourceReason = imu != null
                    ? "Pinpoint detected (Control Hub IMU standby)"
                    : "Pinpoint detected (no IMU backup)";
        } else if (imu != null) {
            headingSource = HeadingSource.CONTROL_HUB_IMU;
            headingSourceReason = DriveConstants.kUsePinpoint
                    ? pinpointProblem + " -> using Control Hub IMU"
                    : "kUsePinpoint = false -> using Control Hub IMU";
        } else {
            headingSource = HeadingSource.NONE;
            headingSourceReason = (pinpointProblem != null ? pinpointProblem + "; " : "")
                    + "Control Hub IMU '" + DriveConstants.kImuName
                    + "' unavailable -> Field Mode disabled";
        }
    }

    // ===== 每圈更新與 heading =====

    public void periodic() {
        // 每圈刷新四顆 module 的 absolute encoder 與 fault 狀態。
        // 這裡不直接下達 drive 指令，只更新感測器狀態。
        for (SwerveModule module : modules) {
            module.refreshAngle();
        }
        updateHeadingSource();
    }

    /**
     * Sets the current robot direction as heading 0 for the active source.
     * Pinpoint keeps its x/y position and only resets heading; the IMU stores
     * a software offset without resetting the hardware.
     */
    public void zeroHeading() {
        switch (headingSource) {
            case PINPOINT:
                Pose2d pose = pinpointLocalizer.getPose();
                pinpointLocalizer.resetPose(new Pose2d(pose.getX(), pose.getY(), 0.0));
                break;
            case CONTROL_HUB_IMU:
                imuHeadingOffsetDeg = readImuYawDeg();
                break;
            default:
                break;
        }
    }

    /**
     * Heading in degrees, roughly -180 to +180, counter-clockwise positive.
     * Returns NaN when no heading source is available.
     */
    public double getHeading() {
        switch (headingSource) {
            case PINPOINT:
                return Math.IEEEremainder(
                        Math.toDegrees(pinpointLocalizer.getPose().getHeading()), 360.0);
            case CONTROL_HUB_IMU:
                return Math.IEEEremainder(readImuYawDeg() - imuHeadingOffsetDeg, 360.0);
            default:
                return Double.NaN;
        }
    }

    public Rotation2d getRotation2d() {
        return Rotation2d.fromDegrees(getHeading());
    }

    /** True when the active heading source can be trusted for Field Mode. */
    public boolean isHeadingAvailable() {
        switch (headingSource) {
            case PINPOINT:
                return pinpointLocalizer.isHealthy();
            case CONTROL_HUB_IMU:
                return true;
            default:
                return false;
        }
    }

    /** True when the active source also reports robot position (Pinpoint only). */
    public boolean hasPosition() {
        return headingSource == HeadingSource.PINPOINT && pinpointLocalizer.isHealthy();
    }

    /** Pinpoint field pose in metres/radians, or null when the active source has no position. */
    public Pose2d getPose() {
        return headingSource == HeadingSource.PINPOINT ? pinpointLocalizer.getPose() : null;
    }

    public HeadingSource getHeadingSource() {
        return headingSource;
    }

    /** Why this heading source was chosen, for Driver Station / Panels telemetry. */
    public String getHeadingSourceReason() {
        return headingSourceReason;
    }

    /** True after Pinpoint failed during the run and the IMU took over. */
    public boolean isPinpointFallbackActive() {
        return pinpointFallbackActive;
    }

    /** Detected Pinpoint, or null when Pinpoint is disabled or not detected. */
    public PinpointLocalizer getPinpointLocalizer() {
        return pinpointLocalizer;
    }

    // ===== Drive 指令 =====

    public void drive(double xSpeedMetersPerSecond, double ySpeedMetersPerSecond,
                      double rotationRadiansPerSecond, boolean fieldOriented) {
        // 沒有可信任的 heading 時，Field Mode 會轉錯方向，改用 Robot Mode 比較安全。
        if (fieldOriented && isHeadingAvailable()) {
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
        // 重新讀 SharedPreferences 裡的 offset。通常對應 TeleOp 的 B 鍵。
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
        return new SwerveModule(
                hardwareMap,
                moduleName,
                driveMotorName,
                turningServoName,
                absoluteEncoderName,
                driveReversed,
                turningServoReversed,
                analogReversed,
                analogMinVolts,
                analogMaxVolts,
                fallbackOffsetRad,
                offsetPreferenceKey);
    }

    private void updateHeadingSource() {
        if (headingSource != HeadingSource.PINPOINT) {
            return;
        }
        pinpointLocalizer.update();
        if (pinpointLocalizer.isHealthy() || imu == null) {
            return;
        }
        // Pinpoint 連續讀值失敗：切到 Control Hub IMU。
        // 用 Pinpoint 最後一個有效角度當 IMU 的基準，讓 Field Mode 方向不會突然跳。
        double lastGoodHeadingDeg = Math.toDegrees(pinpointLocalizer.getPose().getHeading());
        imuHeadingOffsetDeg = readImuYawDeg() - lastGoodHeadingDeg;
        headingSource = HeadingSource.CONTROL_HUB_IMU;
        pinpointFallbackActive = true;
        headingSourceReason = "Pinpoint lost during run ("
                + pinpointLocalizer.getStatus() + ") -> switched to Control Hub IMU";
    }

    private double readImuYawDeg() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private static IMU tryInitializeControlHubImu(HardwareMap hardwareMap) {
        // Control Hub 內建 IMU。Logo/USB 方向要符合機器人實際安裝方向。
        IMU found = hardwareMap.tryGet(IMU.class, DriveConstants.kImuName);
        if (found == null) {
            return null;
        }
        try {
            boolean ok = found.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    DriveConstants.kImuLogoFacingDirection,
                    DriveConstants.kImuUsbFacingDirection)));
            return ok ? found : null;
        } catch (RuntimeException e) {
            return null;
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
        if (!Double.isFinite(ModuleConstants.kTurnP)
                || !Double.isFinite(ModuleConstants.kTurnI)
                || !Double.isFinite(ModuleConstants.kTurnD)
                || !Double.isFinite(ModuleConstants.kTurnMaxOutput)
                || ModuleConstants.kTurnMaxOutput < 0.0
                || ModuleConstants.kTurnMaxOutput > 1.0
                || !Double.isFinite(ModuleConstants.kTurnInitMaxOutput)
                || ModuleConstants.kTurnInitMaxOutput < 0.0
                || ModuleConstants.kTurnInitMaxOutput > 1.0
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
}
