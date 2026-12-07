package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;

@TeleOp(name = "_4_Swerve Auto Set Offset", group = "Swerve Diagnostics")
public class _4_SwerveAutoSetOffset extends LinearOpMode {

    @Override
    public void runOpMode() {
        // 用途：把「目前手動擺好的直走方向」存成每顆 module 的 forward offset。
        // 存完後，下次上電會自動讀這個 offset，不需要重新編譯。
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap, false);
        telemetry.addLine("Point all wheels physically forward, then press A to save offsets.");
        telemetry.addLine("Press X to clear saved offsets and use Constants fallback.");
        telemetry.addLine("offset 顯示為 deg，可直接抄到 Constants 的 k...FallbackOffsetDeg。");
        telemetry.update();
        waitForStart();

        String lastResult = "";
        while (opModeIsActive()) {
            swerve.periodic();
            if (gamepad1.aWasPressed()) {
                // A：把目前四顆輪子的 raw wheel angle 存成直走方向。
                // 四顆要嘛全部存、要嘛全部不存：只存三顆會讓底盤 offset 混用新舊值。
                if (!swerve.isReadyForCommand()) {
                    lastResult = "NOT SAVED: a module is not OK (check state/V below), fix it and press A again";
                } else {
                    StringBuilder failed = new StringBuilder();
                    for (SwerveModule module : new SwerveModule[] {
                            swerve.getFrontLeft(), swerve.getFrontRight(),
                            swerve.getBackLeft(), swerve.getBackRight()}) {
                        if (!module.saveCurrentPositionAsForward()) {
                            failed.append(module.getModuleName()).append(' ');
                        }
                    }
                    lastResult = failed.length() == 0
                            ? "SAVED all 4 offsets"
                            : "WARNING: save failed for " + failed
                                    + "- those keep their old offset; press A again";
                }
            }
            if (gamepad1.xWasPressed()) {
                // X：清除場上校正值，回到 Constants 裡的 fallback offset。
                swerve.getFrontLeft().clearSavedOffset();
                swerve.getFrontRight().clearSavedOffset();
                swerve.getBackLeft().clearSavedOffset();
                swerve.getBackRight().clearSavedOffset();
                lastResult = "CLEARED saved offsets (using Constants fallback)";
            }
            if (!lastResult.isEmpty()) {
                telemetry.addLine(lastResult);
            }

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
        // src：offset 來源，PREFERENCES = Control Hub 存檔，CONSTANTS = Constants fallback。
        // * 全部以 deg 顯示；Preferences 內實際存的是 rad。
        telemetry.addData(module.getModuleName(),
                "state %s src %s raw %.1f° offset %.1f° calibrated %.1f°",
                module.getModuleState(),
                module.getOffsetSource(),
                Math.toDegrees(module.getRawWheelAngleRad()),
                Math.toDegrees(module.getSavedForwardOffsetRad()),
                Math.toDegrees(module.getCurrentAngleRad()));
    }
}
