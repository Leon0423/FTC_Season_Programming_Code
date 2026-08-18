package org.firstinspires.ftc.teamcode.swerve;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants.CalibrationConstants;
import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.swerveutil.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.swerveutil.Rotation2d;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveModuleState;
import org.firstinspires.ftc.teamcode.swerveutil.Translation2d;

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

    public SwerveSubsystem(HardwareMap hardwareMap) {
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

        // ===== IMU 初始化 =====
        // Control Hub 內建 IMU。Logo/USB 方向要符合機器人實際安裝方向。
        imu = hardwareMap.get(IMU.class, DriveConstants.kImuName);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                DriveConstants.kImuLogoFacingDirection,
                DriveConstants.kImuUsbFacingDirection)));
    }

    // ===== 每圈更新與 heading =====

    public void periodic() {
        // 每圈刷新四顆 module 的 absolute encoder 與 fault 狀態。
        // 這裡不直接下達 drive 指令，只更新感測器狀態。
        for (SwerveModule module : modules) {
            module.refreshAngle();
        }
    }

    public void zeroHeading() {
        // 不重設 IMU 硬體本身，只記住目前角度當作新的 0 度。
        headingOffsetDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    public double getHeading() {
        // 回傳以 zeroHeading() 為基準的 heading，範圍約為 -180 到 +180 度。
        double raw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        return Math.IEEEremainder(raw - headingOffsetDeg, 360.0);
    }

    public Rotation2d getRotation2d() {
        return Rotation2d.fromDegrees(getHeading());
    }

    // ===== Drive 指令 =====

    public void drive(double xSpeedMetersPerSecond, double ySpeedMetersPerSecond,
                      double rotationRadiansPerSecond, boolean fieldOriented) {
        // fieldOriented = true 時，先把場地座標速度轉成機器人座標速度。
        ChassisSpeeds chassisSpeeds = fieldOriented
                ? ChassisSpeeds.fromFieldRelativeSpeeds(
                xSpeedMetersPerSecond,
                ySpeedMetersPerSecond,
                rotationRadiansPerSecond,
                getRotation2d())
                : new ChassisSpeeds(xSpeedMetersPerSecond, ySpeedMetersPerSecond,
                rotationRadiansPerSecond);
        setModuleStates(kinematics.toSwerveModuleStates(chassisSpeeds));
    }

    public void setModuleStates(SwerveModuleState[] states) {
        // 如果某顆輪子的目標速度超過物理最大速度，整組等比例縮小。
        SwerveDriveKinematics.normalizeWheelSpeeds(
                states, DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        for (int i = 0; i < modules.length; i++) {
            modules[i].setDesiredState(states[i]);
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
        frontLeft.alignTurningOnly(Math.toRadians(45.0), false);
        frontRight.alignTurningOnly(Math.toRadians(-45.0), false);
        backLeft.alignTurningOnly(Math.toRadians(-45.0), false);
        backRight.alignTurningOnly(Math.toRadians(45.0), false);
    }

    // ===== 安全停機與校正 =====

    public void stopModules() {
        for (SwerveModule module : modules) {
            module.stop();
        }
    }

    public void stopDriveMotorsOnly() {
        for (SwerveModule module : modules) {
            module.stopDriveOnly();
        }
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
                fallbackOffsetRad,
                offsetPreferenceKey);
    }
}
