package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveJoystickCmd;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;

/**
 * Swerve 手動駕駛（LinearOpMode）
 *
 *   按鍵配置（gamepad1）：
 *     左搖桿     平移（往前 / 往左）
 *     右搖桿 X   旋轉
 *     A          重設駕駛視角（目前車頭方向 = 駕駛手的前方，朝向設成 kDriverForwardHeadingDeg）
 *     B          開 / 關 heading hold（放開右搖桿後自動鎖住車頭方向）
 *     LB         切換 Field-centric / Robot-centric
 *     dpad ↑ / ↓ 平移速度 ± 一格（OIConstants.kSpeedStepPercent）
 *     dpad → / ← 旋轉速度 ± 一格
 *
 *   Telemetry 會顯示 loop 時間（ms / Hz），超過 OIConstants.kLoopWarningMs 會警告
 *   起始位置：Auto 有存位置（PoseStorage）且沒過期就從那裡開始，否則用 TeleOpStartConstants
 *
 * 檔案分區：
 *   1. 欄位：底盤 / 駕駛
 *   2. 欄位：模式與按鍵狀態、loop 計時
 *   3. 主流程 runOpMode
 *   4. 按鍵處理
 *   5. Telemetry
 *   6. 工具方法（loop 計時、起始位置文字）
 */
@TeleOp(name = "Swerve_TeleOp", group = "Swerve")
public class Swerve_TeleOp extends LinearOpMode {

    // =====================================================================
    // 1. 欄位：底盤 / 駕駛
    // =====================================================================

    private SwerveSubsystem swerve;
    private SwerveJoystickCmd joystickCmd;

    // =====================================================================
    // 2. 欄位：模式與按鍵狀態
    // =====================================================================

    // * 預設 field-centric，按 LB 切換
    private boolean fieldRelative = true;

    // 2-1 loop 計時
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0.0;      // 單位 ms：這一圈花的時間
    private double loopAvgMs = 0.0;   // 單位 ms：平滑後的平均（看趨勢用）
    private double loopMaxMs = 0.0;   // 單位 ms：START 後最慢的一圈

    // =====================================================================
    // 3. 主流程
    // =====================================================================

    @Override
    public void runOpMode() throws InterruptedException {
        // 3-1 初始化底盤與搖桿駕駛
        // * 建立 SwerveSubsystem 時，位置 / 朝向直接設成 Auto 結束的位置（PoseStorage）
        // * 或 TeleOpStartConstants（不歸零、不校正 Pinpoint）
        swerve = new SwerveSubsystem(hardwareMap);

        // 3-1-1 TeleOp 用自己的電壓補償設定（預設關：全推 = 功率 1.0）
        swerve.setVoltageCompensation(DriveConstants.kTeleOpVoltageCompensation);

        // ! FTC 搖桿：往前推 = 負值、往右推 = 正值，
        // ! 而底盤座標是「往前、往左、逆時針」為正，所以三個軸都要加負號
        joystickCmd = new SwerveJoystickCmd(swerve,
                () -> (double) -gamepad1.left_stick_y,   // 往前
                () -> (double) -gamepad1.left_stick_x,   // 往左
                () -> (double) -gamepad1.right_stick_x,  // 逆時針
                () -> fieldRelative);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Gyro", swerve.getGyroType());
        telemetry.addData("Start Pose", getStartPoseText());
        telemetry.update();

        waitForStart();

        // 3-2 開始駕駛：重設加速度限制器
        joystickCmd.initialize();
        loopTimer.reset();

        while (opModeIsActive()) {
            // 3-2-1 量這一圈的時間（上一圈開始 → 這一圈開始）
            updateLoopTime();

            // 3-3 先更新陀螺儀 / 里程計
            swerve.periodic();

            // 3-4 處理按鍵（重設陀螺儀、切換模式）
            handleButtons();

            // 3-5 搖桿駕駛輸出
            joystickCmd.execute();

            // 3-6 顯示資料
            updateTelemetry();
        }

        // 3-7 結束時停止所有模組
        joystickCmd.end(false);
    }

    // =====================================================================
    // 4. 按鍵處理
    // =====================================================================

    private void handleButtons() {
        // 4-1 A：重設駕駛視角，目前車頭方向變成 kDriverForwardHeadingDeg（預設 0° = 跟舊版 zeroHeading 相同）
        // ! heading hold 的目標要一起清掉，不然車子會轉回舊座標系的目標角度
        if (gamepad1.aWasPressed()) {
            swerve.resetDriverForward();
            joystickCmd.resetHeadingHold();
        }

        // 4-1-1 B：heading hold 開 / 關
        if (gamepad1.bWasPressed()) joystickCmd.toggleHeadingHold();

        // 4-2 LB：切換 Field-centric / Robot-centric
        if (gamepad1.leftBumperWasPressed()) fieldRelative = !fieldRelative;

        // 4-3 dpad ↑ / ↓：平移速度 ± 一格
        if (gamepad1.dpadUpWasPressed()) joystickCmd.changeDriveSpeedPercent(+OIConstants.kSpeedStepPercent);
        if (gamepad1.dpadDownWasPressed()) joystickCmd.changeDriveSpeedPercent(-OIConstants.kSpeedStepPercent);

        // 4-4 dpad → / ←：旋轉速度 ± 一格
        if (gamepad1.dpadRightWasPressed()) joystickCmd.changeTurnSpeedPercent(+OIConstants.kSpeedStepPercent);
        if (gamepad1.dpadLeftWasPressed()) joystickCmd.changeTurnSpeedPercent(-OIConstants.kSpeedStepPercent);
    }

    // =====================================================================
    // 5. Telemetry
    // =====================================================================

    private void updateTelemetry() {
        telemetry.addData("Mode", fieldRelative
                ? String.format("FIELD-centric（駕駛視角 %.0f°）", joystickCmd.getDriverForwardDeg())
                : "ROBOT-centric");
        telemetry.addData("Start Pose", getStartPoseText());
        telemetry.addData("Speed", "平移 %.0f%%   旋轉 %.0f%%",
                joystickCmd.getDriveSpeedPercent(), joystickCmd.getTurnSpeedPercent());
        telemetry.addData("Heading Hold", !joystickCmd.isHeadingHoldEnabled() ? "OFF"
                : joystickCmd.isHoldingHeading()
                        ? String.format("鎖定 %.1f°", joystickCmd.getHeadingHoldTargetDeg())
                        : "等待（旋轉中）");
        telemetry.addData("Loop", "%.1f ms（%.0f Hz）  平均 %.1f ms  最慢 %.1f ms",
                loopMs, loopMs > 0 ? 1000.0 / loopMs : 0.0, loopAvgMs, loopMaxMs);
        if (loopAvgMs > OIConstants.kLoopWarningMs) {
            telemetry.addLine("! loop 太慢：轉向會抖、反應變慢（檢查 telemetry 數量、I2C 裝置）");
        }
        telemetry.addLine("A = 重設駕駛視角   B = Heading hold   LB = 切換模式   dpad ↑↓ 平移速度 / →← 旋轉速度");
        swerve.addTelemetry(telemetry);
        telemetry.update();
    }

    // =====================================================================
    // 6. 工具方法
    // =====================================================================

    /** 更新 loop 時間：本圈、平滑平均、最大值 */
    private void updateLoopTime() {
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        // 6-1 平均用指數平滑（新值佔 10%），第一圈直接用本圈
        loopAvgMs = (loopAvgMs == 0.0) ? loopMs : loopAvgMs * 0.9 + loopMs * 0.1;
        loopMaxMs = Math.max(loopMaxMs, loopMs);
    }

    /** 起始位置來源文字（telemetry 用） */
    private String getStartPoseText() {
        return swerve.wasStartPoseFromAuto()
                ? "Auto 結束位置（PoseStorage）"
                : "TeleOpStartConstants";
    }
}
