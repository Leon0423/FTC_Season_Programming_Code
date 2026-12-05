package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveMath;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveModuleState;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Translation2d;

@TeleOp(name = "_0_Swerve Kinematics Self Test", group = "Swerve Diagnostics")
public class _0_SwerveKinematicsSelfTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        // 用途：純數學檢查，不會控制任何硬體。
        // 目標是確認 module 順序、x/y 正負號、旋轉方向是否合理。
        SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
                new Translation2d(DriveConstants.kWheelBaseMeters / 2.0,
                        DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(DriveConstants.kWheelBaseMeters / 2.0,
                        -DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(-DriveConstants.kWheelBaseMeters / 2.0,
                        DriveConstants.kTrackWidthMeters / 2.0),
                new Translation2d(-DriveConstants.kWheelBaseMeters / 2.0,
                        -DriveConstants.kTrackWidthMeters / 2.0));
        waitForStart();

        while (opModeIsActive()) {
            telemetry.addLine("Order: FL, FR, BL, BR");
            // 這些案例是固定輸入，方便人工檢查輸出的角度/速度是否符合直覺。
            printCase("Forward", kinematics, new ChassisSpeeds(1.0, 0.0, 0.0));
            printCase("Strafe Left", kinematics, new ChassisSpeeds(0.0, 1.0, 0.0));
            printCase("Rotate CCW", kinematics, new ChassisSpeeds(0.0, 0.0, 1.0));
            printCase("45 Deg", kinematics, new ChassisSpeeds(1.0, 1.0, 0.0));
            printCase("Mixed", kinematics, new ChassisSpeeds(0.6, 0.3, 1.0));
            telemetry.addData("Continuous sweep", continuousInputCheck(kinematics));
            telemetry.addData("Speed normalization", speedNormalizationCheck(kinematics));
            telemetry.addData("angleDiff -178,178", "%.1f deg",
                    Math.toDegrees(SwerveMath.angleDifferenceRad(
                            Math.toRadians(-178.0), Math.toRadians(178.0))));
            telemetry.addData("angleDiff 178,-178", "%.1f deg",
                    Math.toDegrees(SwerveMath.angleDifferenceRad(
                            Math.toRadians(178.0), Math.toRadians(-178.0))));
            telemetry.update();
            sleep(250);
        }
    }

    private void printCase(String label, SwerveDriveKinematics kinematics, ChassisSpeeds speeds) {
        // 顯示格式：每顆 module 是「角度/速度」。
        // 例如 FL 0.0/1.00 代表前左輪目標 0 度、速度 1.00 m/s。
        SwerveModuleState[] states = kinematics.toSwerveModuleStates(speeds);
        telemetry.addData(label,
                "FL %.1f/%.2f FR %.1f/%.2f BL %.1f/%.2f BR %.1f/%.2f",
                states[0].angle.getDegrees(), states[0].speedMetersPerSecond,
                states[1].angle.getDegrees(), states[1].speedMetersPerSecond,
                states[2].angle.getDegrees(), states[2].speedMetersPerSecond,
                states[3].angle.getDegrees(), states[3].speedMetersPerSecond);
    }

    private String continuousInputCheck(SwerveDriveKinematics kinematics) {
        // Simulate repeated forward/back/left/right/rotation and mixed inputs,
        // rather than checking only one static joystick pose.
        for (int i = 0; i <= 720; i++) {
            double phase = i * Math.PI / 180.0;
            ChassisSpeeds command = new ChassisSpeeds(
                    DriveConstants.kPhysicalMaxSpeedMetersPerSecond * Math.sin(phase),
                    DriveConstants.kPhysicalMaxSpeedMetersPerSecond * Math.cos(phase * 0.73),
                    DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond
                            * Math.sin(phase * 1.37));
            SwerveModuleState[] states = kinematics.toSwerveModuleStates(command);
            SwerveDriveKinematics.normalizeWheelSpeeds(
                    states, DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
            for (SwerveModuleState state : states) {
                if (!Double.isFinite(state.speedMetersPerSecond)
                        || !Double.isFinite(state.angle.getRadians())
                        || Math.abs(state.speedMetersPerSecond)
                        > DriveConstants.kPhysicalMaxSpeedMetersPerSecond + 1.0e-9) {
                    return "FAIL at sample " + i;
                }
            }
        }
        return "PASS (721 continuous samples)";
    }

    private String speedNormalizationCheck(SwerveDriveKinematics kinematics) {
        SwerveModuleState[] states = kinematics.toSwerveModuleStates(
                new ChassisSpeeds(
                        DriveConstants.kPhysicalMaxSpeedMetersPerSecond,
                        DriveConstants.kPhysicalMaxSpeedMetersPerSecond,
                        DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond));
        SwerveDriveKinematics.normalizeWheelSpeeds(
                states, DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        double max = 0.0;
        for (SwerveModuleState state : states) {
            max = Math.max(max, Math.abs(state.speedMetersPerSecond));
        }
        return max <= DriveConstants.kPhysicalMaxSpeedMetersPerSecond + 1.0e-9
                ? String.format("PASS (max %.3f m/s)", max)
                : String.format("FAIL (max %.3f m/s)", max);
    }
}
