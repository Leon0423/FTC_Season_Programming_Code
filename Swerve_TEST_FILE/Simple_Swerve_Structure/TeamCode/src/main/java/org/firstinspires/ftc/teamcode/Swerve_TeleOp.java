package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Swerve.SwerveJoystickCmd;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;

/**
 * Swerve 手動駕駛（LinearOpMode）
 *
 *   按鍵配置（gamepad1）：
 *     左搖桿     平移（往前 / 往左）
 *     右搖桿 X   旋轉
 *     A          重設陀螺儀（目前車頭方向設為場地前方）
 *     LB         切換 Field-centric / Robot-centric
 *
 * 檔案分區：
 *   1. 欄位：底盤 / 駕駛
 *   2. 欄位：模式與按鍵狀態
 *   3. 主流程 runOpMode
 *   4. 按鍵處理
 *   5. Telemetry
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

    // =====================================================================
    // 3. 主流程
    // =====================================================================

    @Override
    public void runOpMode() throws InterruptedException {
        // 3-1 初始化底盤與搖桿駕駛
        // ! 建立 SwerveSubsystem 時會校正陀螺儀，此時機器人要靜止
        swerve = new SwerveSubsystem(hardwareMap);

        // ! FTC 搖桿：往前推 = 負值、往右推 = 正值，
        // ! 而底盤座標是「往前、往左、逆時針」為正，所以三個軸都要加負號
        joystickCmd = new SwerveJoystickCmd(swerve,
                () -> (double) -gamepad1.left_stick_y,   // 往前
                () -> (double) -gamepad1.left_stick_x,   // 往左
                () -> (double) -gamepad1.right_stick_x,  // 逆時針
                () -> fieldRelative);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Gyro", swerve.getGyroType());
        telemetry.update();

        waitForStart();

        // 3-2 開始駕駛：重設加速度限制器
        joystickCmd.initialize();

        while (opModeIsActive()) {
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
        // 4-1 A：重設陀螺儀，目前車頭方向變成 0°
        if (gamepad1.aWasPressed()) {
            swerve.zeroHeading();
        }

        // 4-2 LB：切換 Field-centric / Robot-centric
        if (gamepad1.leftBumperWasPressed()) {
            fieldRelative = !fieldRelative;
        }
    }

    // =====================================================================
    // 5. Telemetry
    // =====================================================================

    private void updateTelemetry() {
        telemetry.addData("Mode", fieldRelative ? "FIELD-centric" : "ROBOT-centric");
        telemetry.addLine("A = 重設陀螺儀   LB = 切換模式");
        swerve.addTelemetry(telemetry);
        telemetry.update();
    }
}
