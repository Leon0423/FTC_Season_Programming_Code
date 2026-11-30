package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;

@TeleOp(name = "Swerve Auto Set Offset", group = "Swerve Diagnostics")
public class SwerveAutoSetOffset extends LinearOpMode {
    // lastA / lastX 用來避免按住按鍵時重複存取 SharedPreferences。
    private boolean lastA;
    private boolean lastX;

    @Override
    public void runOpMode() {
        // 用途：把「目前手動擺好的直走方向」存成每顆 module 的 forward offset。
        // 存完後，下次上電會自動讀這個 offset，不需要重新編譯。
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap, false);
        telemetry.addLine("Point all wheels physically forward, then press A to save offsets.");
        telemetry.addLine("Press X to clear saved offsets and use Constants fallback.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            swerve.periodic();
            if (gamepad1.a && !lastA) {
                // A：把目前四顆輪子的 raw wheel angle 存成直走方向。
                swerve.getFrontLeft().saveCurrentPositionAsForward();
                swerve.getFrontRight().saveCurrentPositionAsForward();
                swerve.getBackLeft().saveCurrentPositionAsForward();
                swerve.getBackRight().saveCurrentPositionAsForward();
            }
            if (gamepad1.x && !lastX) {
                // X：清除場上校正值，回到 Constants 裡的 fallback offset。
                swerve.getFrontLeft().clearSavedOffset();
                swerve.getFrontRight().clearSavedOffset();
                swerve.getBackLeft().clearSavedOffset();
                swerve.getBackRight().clearSavedOffset();
            }
            lastA = gamepad1.a;
            lastX = gamepad1.x;

            telemetry.addLine("A: save current physical forward offsets");
            telemetry.addLine("X: clear saved offsets");
            addOffset(swerve.getFrontLeft());
            addOffset(swerve.getFrontRight());
            addOffset(swerve.getBackLeft());
            addOffset(swerve.getBackRight());
            telemetry.update();
        }
        swerve.stopModules();
    }

    private void addOffset(SwerveModule module) {
        // raw：目前 encoder 讀到的原始輪角。
        // offset：已儲存的直走方向偏移量。
        // calibrated：raw - offset，理想上直走方向要接近 0 度。
        telemetry.addData(module.getModuleName(),
                "state %s raw %.1f offset %.1f calibrated %.1f",
                module.getModuleState(),
                Math.toDegrees(module.getRawWheelAngleRad()),
                Math.toDegrees(module.getSavedForwardOffsetRad()),
                Math.toDegrees(module.getCurrentAngleRad()));
    }
}
