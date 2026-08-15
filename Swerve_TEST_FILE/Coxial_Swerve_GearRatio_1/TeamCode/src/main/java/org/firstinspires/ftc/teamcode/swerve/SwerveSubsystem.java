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
    private final SwerveModule frontLeft;
    private final SwerveModule frontRight;
    private final SwerveModule backLeft;
    private final SwerveModule backRight;
    private final SwerveDriveKinematics kinematics;
    private final IMU imu;
    private double headingOffsetDeg;

    public SwerveSubsystem(HardwareMap hardwareMap) {
        frontLeft = new SwerveModule(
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
        frontRight = new SwerveModule(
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
        backLeft = new SwerveModule(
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
        backRight = new SwerveModule(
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

        kinematics = new SwerveDriveKinematics(
                new Translation2d(DriveConstants.kWheelBaseMeters / 2.0,
                        DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(DriveConstants.kWheelBaseMeters / 2.0,
                        -DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(-DriveConstants.kWheelBaseMeters / 2.0,
                        DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(-DriveConstants.kWheelBaseMeters / 2.0,
                        -DriveConstants.kTrackWidthMeters / 2.0));

        imu = hardwareMap.get(IMU.class, DriveConstants.kImuName);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                DriveConstants.kImuLogoFacingDirection,
                DriveConstants.kImuUsbFacingDirection)));
    }

    public void periodic() {
        frontLeft.refreshAngle();
        frontRight.refreshAngle();
        backLeft.refreshAngle();
        backRight.refreshAngle();
    }

    public void zeroHeading() {
        headingOffsetDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    public double getHeading() {
        double raw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        return Math.IEEEremainder(raw - headingOffsetDeg, 360.0);
    }

    public Rotation2d getRotation2d() {
        return Rotation2d.fromDegrees(getHeading());
    }

    public void drive(double xSpeedMetersPerSecond, double ySpeedMetersPerSecond,
                      double rotationRadiansPerSecond, boolean fieldOriented) {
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
        SwerveDriveKinematics.normalizeWheelSpeeds(
                states, DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        frontLeft.setDesiredState(states[0]);
        frontRight.setDesiredState(states[1]);
        backLeft.setDesiredState(states[2]);
        backRight.setDesiredState(states[3]);
    }

    public void alignAllModulesToZero() {
        frontLeft.alignToZeroForInit();
        frontRight.alignToZeroForInit();
        backLeft.alignToZeroForInit();
        backRight.alignToZeroForInit();
    }

    public void setXLockPose() {
        frontLeft.alignTurningOnly(Math.toRadians(45.0), false);
        frontRight.alignTurningOnly(Math.toRadians(-45.0), false);
        backLeft.alignTurningOnly(Math.toRadians(-45.0), false);
        backRight.alignTurningOnly(Math.toRadians(45.0), false);
    }

    public void stopModules() {
        frontLeft.stop();
        frontRight.stop();
        backLeft.stop();
        backRight.stop();
    }

    public void stopDriveMotorsOnly() {
        frontLeft.stopDriveOnly();
        frontRight.stopDriveOnly();
        backLeft.stopDriveOnly();
        backRight.stopDriveOnly();
    }

    public void reloadCalibration() {
        frontLeft.reloadCalibration();
        frontRight.reloadCalibration();
        backLeft.reloadCalibration();
        backRight.reloadCalibration();
    }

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
}
