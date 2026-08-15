package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

public final class Constants {
    private Constants() {
    }

    public static final class ModuleConstants {
        private ModuleConstants() {
        }

        public static final double kWheelDiameterMeters = 0.058;
        public static final double kDriveGearRatio = 1.0 / 8.8;
        public static final double kDriveEncoderTicksPerMotorRev = 28.0;
        public static final double kDriveTicksToMeters =
                (Math.PI * kWheelDiameterMeters * kDriveGearRatio) / kDriveEncoderTicksPerMotorRev;

        public static final double kAnalogEncoderRangeVolts = 3.3;
        public static final double kServoTurnsPerWheelTurn = 1.0;

        public static final double kTurnP = 1.0;
        public static final double kTurnI = 0.0;
        public static final double kTurnD = 0.0;
        public static final double kTurnMaxOutput = 0.60;
        public static final double kTurnInitMaxOutput = 0.25;
        public static final double kTurnDeadbandRad = Math.toRadians(1.5);
        public static final double kTurnIntegralMin = -0.25;
        public static final double kTurnIntegralMax = 0.25;

        public static final boolean kEnableDrivePID = false;
        public static final double kDriveP = 0.0;
        public static final double kDriveI = 0.0;
        public static final double kDriveD = 0.0;

        public static final double kAnalogMinValidVolts = 0.02;
        public static final double kAnalogMaxValidVolts = 3.28;
        public static final double kAnalogMaxDeltaRadPerLoop = Math.toRadians(45.0);
        public static final int kAnalogInvalidSampleThreshold = 3;
    }

    public static final class DriveConstants {
        private DriveConstants() {
        }

        public static final String kFrontLeftDriveMotorName = "FL";
        public static final String kFrontRightDriveMotorName = "FR";
        public static final String kBackLeftDriveMotorName = "BL";
        public static final String kBackRightDriveMotorName = "BR";

        public static final String kFrontLeftTurningServoName = "FLTurn";
        public static final String kFrontRightTurningServoName = "FRTurn";
        public static final String kBackLeftTurningServoName = "BLTurn";
        public static final String kBackRightTurningServoName = "BRTurn";

        public static final String kFrontLeftAbsoluteEncoderName = "FLEncoder";
        public static final String kFrontRightAbsoluteEncoderName = "FREncoder";
        public static final String kBackLeftAbsoluteEncoderName = "BLEncoder";
        public static final String kBackRightAbsoluteEncoderName = "BREncoder";

        public static final String kImuName = "imu";

        public static final boolean kFrontLeftDriveReversed = false;
        public static final boolean kFrontRightDriveReversed = true;
        public static final boolean kBackLeftDriveReversed = false;
        public static final boolean kBackRightDriveReversed = true;

        public static final boolean kFrontLeftTurningServoReversed = false;
        public static final boolean kFrontRightTurningServoReversed = false;
        public static final boolean kBackLeftTurningServoReversed = false;
        public static final boolean kBackRightTurningServoReversed = false;

        public static final boolean kFrontLeftAnalogReversed = false;
        public static final boolean kFrontRightAnalogReversed = false;
        public static final boolean kBackLeftAnalogReversed = false;
        public static final boolean kBackRightAnalogReversed = false;

        public static final double kFrontLeftFallbackOffsetRad = 0.0;
        public static final double kFrontRightFallbackOffsetRad = 0.0;
        public static final double kBackLeftFallbackOffsetRad = 0.0;
        public static final double kBackRightFallbackOffsetRad = 0.0;

        public static final double kTrackWidthMeters = 0.22;
        public static final double kWheelBaseMeters = 0.22;

        public static final double kPhysicalMaxSpeedMetersPerSecond = 0.764;
        public static final double kPhysicalMaxAngularSpeedRadiansPerSecond = 10.879;
        public static final double kTeleDriveMaxSpeedMetersPerSecond = kPhysicalMaxSpeedMetersPerSecond;
        public static final double kTeleDriveMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxAngularSpeedRadiansPerSecond;
        public static final double kTeleDriveMaxAccelerationUnitsPerSecond = 3.0;
        public static final double kTeleDriveMaxAngularAccelerationUnitsPerSecond = 3.0;

        public static final RevHubOrientationOnRobot.LogoFacingDirection kImuLogoFacingDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.UP;
        public static final RevHubOrientationOnRobot.UsbFacingDirection kImuUsbFacingDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    }

    public static final class OIConstants {
        private OIConstants() {
        }

        public static final double kDeadband = 0.06;
        public static final double kLoopWarningMs = 40.0;
    }

    public static final class CalibrationConstants {
        private CalibrationConstants() {
        }

        public static final String kPrefsName = "GearRatio1SwerveOffsets";
        public static final String kFrontLeftOffsetKey = "front_left_forward_offset_rad";
        public static final String kFrontRightOffsetKey = "front_right_forward_offset_rad";
        public static final String kBackLeftOffsetKey = "back_left_forward_offset_rad";
        public static final String kBackRightOffsetKey = "back_right_forward_offset_rad";
    }
}
