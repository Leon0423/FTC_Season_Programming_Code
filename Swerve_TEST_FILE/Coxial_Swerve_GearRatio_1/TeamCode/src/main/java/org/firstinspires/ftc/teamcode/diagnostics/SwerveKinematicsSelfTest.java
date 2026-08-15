package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.swerveutil.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveMath;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveModuleState;
import org.firstinspires.ftc.teamcode.swerveutil.Translation2d;

@TeleOp(name = "Swerve Kinematics Self Test", group = "Swerve Diagnostics")
public class SwerveKinematicsSelfTest extends LinearOpMode {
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
}
