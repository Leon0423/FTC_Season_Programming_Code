package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.JoystickDrive;

/**
 * Swerve 手動駕駛
 *
 * 按鍵配置（gamepad1）：
 *   左搖桿       平移（往前 / 往左）
 *   右搖桿 X     旋轉
 *   A            重設駕駛視角（目前車頭 = 駕駛手的前方，朝向設成 kDriverForwardHeadingDeg）
 *   B            開 / 關 heading hold（放開右搖桿後自動鎖住車頭方向）
 *   LB           切換 Field-centric / Robot-centric
 *   dpad ↑ / ↓   平移速度 ± 一格（OIConstants.kSpeedStepPercent）
 *   dpad → / ←   旋轉速度 ± 一格
 *
 * 其他：
 *   - 起始位置：Auto 有存位置（PoseStorage）且沒過期就從那裡開始，否則用 TeleOpStartConstants
 *   - Telemetry 每 100 ms 才組一次（Driver Station 本來就約 250 ms 才更新），縮短 loop 時間
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 主流程 runOpMode
 *   3. 按鍵處理
 *   4. Telemetry
 */
@TeleOp(name = "Swerve_TeleOp", group = "Swerve")
public class Swerve_TeleOp extends LinearOpMode {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 常數
    private static final double kTelemetryPeriodMs = 100.0;   // 單位 ms（鎖死，不調）

    // 1-2 底盤與搖桿計算
    private SwerveSubsystem swerve;
    private final JoystickDrive drive = new JoystickDrive();

    // 1-3 狀態
    private boolean fieldRelative = true;   // 預設 field-centric，按 LB 切換
    private final ElapsedTime telemetryTimer = new ElapsedTime();

    // =====================================================================
    // 2. 主流程
    // =====================================================================

    @Override
    public void runOpMode() throws InterruptedException {
        // 2-1 INIT：建立底盤（位置 / 朝向設成 Auto 結束的位置或 TeleOpStartConstants）
        swerve = new SwerveSubsystem(hardwareMap);
        swerve.setVoltageCompensation(DriveConstants.kTeleOpVoltageCompensation);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Start Pose", swerve.wasStartPoseFromAuto()
                ? "Auto 結束位置（PoseStorage）" : "TeleOpStartConstants");
        telemetry.update();

        // 2-2 START：限制器歸零、loop 計時重新開始
        waitForStart();
        drive.reset();

        while (opModeIsActive()) {
            // 2-3 每圈：先讀感測器（編碼器 / Pinpoint），再處理按鍵，最後輸出
            swerve.periodic();
            handleButtons();

            // 2-3-1 搖桿 → 底盤速度 → 輸出
            // ! FTC 搖桿：往前推 = 負值、往右推 = 正值，
            // ! 而底盤座標是「往前、往左、逆時針」為正，所以三個軸都要加負號
            drive.update(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x,
                    fieldRelative, swerve.getHeading());
            swerve.drive(drive.vxMps, drive.vyMps, drive.omegaRadPerSec, fieldRelative,
                    drive.getControlDtSec());

            // 2-3-2 Telemetry 降頻
            if (telemetryTimer.milliseconds() >= kTelemetryPeriodMs) {
                telemetryTimer.reset();
                updateTelemetry();
            }
        }

        // 2-4 結束：停車
        swerve.stopModules();
    }

    // =====================================================================
    // 3. 按鍵處理
    // =====================================================================

    private void handleButtons() {
        // 3-1 A：重設駕駛視角
        // ! heading hold 的目標要一起清掉，不然車子會轉回舊座標系的目標角度
        if (gamepad1.aWasPressed()) {
            swerve.resetDriverForward();
            drive.resetHeadingHold();
        }

        // 3-2 B：heading hold 開 / 關；LB：切換 Field-centric / Robot-centric
        if (gamepad1.bWasPressed()) drive.toggleHeadingHold();
        if (gamepad1.leftBumperWasPressed()) fieldRelative = !fieldRelative;

        // 3-3 dpad ↑ / ↓：平移速度 ± 一格；dpad → / ←：旋轉速度 ± 一格
        if (gamepad1.dpadUpWasPressed()) drive.changeDriveSpeedPercent(+OIConstants.kSpeedStepPercent);
        if (gamepad1.dpadDownWasPressed()) drive.changeDriveSpeedPercent(-OIConstants.kSpeedStepPercent);
        if (gamepad1.dpadRightWasPressed()) drive.changeTurnSpeedPercent(+OIConstants.kSpeedStepPercent);
        if (gamepad1.dpadLeftWasPressed()) drive.changeTurnSpeedPercent(-OIConstants.kSpeedStepPercent);
    }

    // =====================================================================
    // 4. Telemetry
    // =====================================================================

    private void updateTelemetry() {
        double loopMs = drive.getLoopMs();
        telemetry.addData("Mode", fieldRelative
                ? String.format("FIELD-centric（駕駛視角 %.0f°）", TeleOpStartConstants.kDriverForwardHeadingDeg)
                : "ROBOT-centric");
        telemetry.addData("Speed", "平移 %.0f%%   旋轉 %.0f%%",
                drive.getDriveSpeedPercent(), drive.getTurnSpeedPercent());
        telemetry.addData("Heading Hold", !drive.isHeadingHoldEnabled() ? "OFF"
                : drive.isHoldingHeading()
                        ? String.format("鎖定 %.1f°", Math.toDegrees(drive.getHoldTargetRad()))
                        : "等待（旋轉中）");
        telemetry.addData("Loop", "%.1f ms（%.0f Hz）", loopMs, loopMs > 0 ? 1000.0 / loopMs : 0.0);
        telemetry.addLine("A = 重設駕駛視角   B = Heading hold   LB = 切換模式   dpad ↑↓ 平移速度 / →← 旋轉速度");
        swerve.addTelemetry(telemetry);
        telemetry.update();
    }
}
