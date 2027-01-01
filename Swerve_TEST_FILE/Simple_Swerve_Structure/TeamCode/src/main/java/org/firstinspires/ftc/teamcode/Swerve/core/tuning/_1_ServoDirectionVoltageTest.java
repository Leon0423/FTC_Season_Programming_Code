package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.robot.config.RobotConfig;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PodConfig;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;

/** 測試 1：轉向伺服方向 + 絕對編碼器電壓範圍 */
@TeleOp(name = "Test_1_ServoDirection_Voltage", group = "Swerve Test")
public class _1_ServoDirectionVoltageTest extends LinearOpMode {

    // =====================================================================
    // 1. 常數
    // =====================================================================

    private static final int kAllIndex = 4;
    private static final double kTestPower = 0.3;            // 伺服測試功率 (0 ~ 1)
    private static final double kFeedbackDecideVolts = 0.5;
    private static final double kWrapJumpVolts =
            ModuleConstants.kAnalogInputMaxVolts / 2.0;

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private final PodConfig[] pods = DriveConstants.kAllPods;  // 順序 FL, FR, BL, BR
    private final String[] podNames = new String[4];
    private final CRServo[] servos = new CRServo[4];
    private final AnalogInput[] encoders = new AnalogInput[4];

    private final double[] minVolts = new double[4];           // 看過的最低電壓
    private final double[] maxVolts = new double[4];           // 看過的最高電壓
    private final double[] lastVolts = new double[4];          // 上一個 loop 的電壓
    private final double[] feedbackSumVolts = new double[4];   // 正功率方向累積的角度變化

    private int selectIndex = kAllIndex;
    private double commandPower = 0.0;
    private boolean lastLeft = false;
    private boolean lastRight = false;
    private boolean lastY = false;

    // =====================================================================
    // 3. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        // 3-1 取得硬體、設定伺服方向
        RobotConfig.requireSelected();
        SwerveSubsystem.enableBulkRead(hardwareMap);
        for (int i = 0; i < 4; i++) {
            podNames[i] = pods[i].podName;
            servos[i] = hardwareMap.get(CRServo.class, pods[i].turnServoName);
            encoders[i] = hardwareMap.get(AnalogInput.class, pods[i].turnEncoderName);
            servos[i].setDirection(pods[i].turnServoReversed
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        resetRecords();

        // 3-2 INIT 時可以手轉量電壓
        while (opModeInInit()) {
            updateSensors();
            showTelemetry();
        }

        // 3-3 START 後才讓伺服出力
        while (opModeIsActive()) {
            handleButtons();
            updateSensors();
            applyPower();
            showTelemetry();
        }
        stopAll();
    }

    // =====================================================================
    // 4. 按鍵處理
    // =====================================================================

    private void handleButtons() {
        // 4-1 dpad ← / →：選 pod
        if (gamepad1.dpad_right && !lastRight) selectIndex = cycle(selectIndex, +1);
        if (gamepad1.dpad_left && !lastLeft) selectIndex = cycle(selectIndex, -1);

        // 4-2 Y：重設紀錄
        if (gamepad1.y && !lastY) resetRecords();

        // 4-3 RB 正轉、LB 反轉
        if (gamepad1.right_bumper) commandPower = kTestPower;
        else if (gamepad1.left_bumper) commandPower = -kTestPower;
        else commandPower = 0.0;

        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;
        lastY = gamepad1.y;
    }

    // =====================================================================
    // 5. 控制輸出
    // =====================================================================

    private void applyPower() {
        for (int i = 0; i < 4; i++) {
            servos[i].setPower(isSelected(selectIndex, i) ? commandPower : 0.0);
        }
    }

    private void stopAll() {
        for (CRServo servo : servos) servo.setPower(0.0);
    }

    // =====================================================================
    // 6. 感測器讀取
    // =====================================================================

    private void updateSensors() {
        for (int i = 0; i < 4; i++) {
            double volts = encoders[i].getVoltage();

            // 6-1 電壓範圍
            // ! 經過接縫時偶爾會有一筆突波：連續兩筆都到過的電壓才算，不然 maxV 會量得太大
            minVolts[i] = Math.min(minVolts[i], Math.max(volts, lastVolts[i]));
            maxVolts[i] = Math.max(maxVolts[i], Math.min(volts, lastVolts[i]));

            // 6-2 回授方向：只在這顆 pod 有出力時累積
            double deltaVolts = volts - lastVolts[i];
            boolean powered = isSelected(selectIndex, i) && commandPower != 0.0;
            if (powered && Math.abs(deltaVolts) < kWrapJumpVolts) {
                double encoderSign = pods[i].turnServoReversed ? -1.0 : 1.0;
                feedbackSumVolts[i] += deltaVolts * encoderSign * Math.signum(commandPower);
            }
            lastVolts[i] = volts;
        }
    }

    private void resetRecords() {
        for (int i = 0; i < 4; i++) {
            minVolts[i] = Double.MAX_VALUE;
            maxVolts[i] = -Double.MAX_VALUE;
            lastVolts[i] = encoders[i].getVoltage();
            feedbackSumVolts[i] = 0.0;
        }
    }

    /** 回授方向判斷結果 */
    private String feedbackText(int i) {
        if (Math.abs(feedbackSumVolts[i]) < kFeedbackDecideVolts) return "（再轉一下）";
        return feedbackSumVolts[i] > 0 ? "OK" : "錯誤！先看線有沒有插到別顆，做法見調參網頁「伺服方向與電壓」";
    }

    // =====================================================================
    // 7. Telemetry
    // =====================================================================

    private void showTelemetry() {
        telemetry.addLine("←/→ 選 pod   RB 正轉   LB 反轉   Y 重設");
        telemetry.addLine("選擇：" + selectName(selectIndex, podNames));
        telemetry.addLine("按 RB 從上往下看要是「逆時針」");

        for (int i = 0; i < 4; i++) {
            if (!isSelected(selectIndex, i)) continue;
            boolean reversed = pods[i].turnServoReversed;
            boolean measured = maxVolts[i] >= minVolts[i];

            telemetry.addLine();
            telemetry.addLine("[" + podNames[i] + "]  回授：" + feedbackText(i));
            telemetry.addLine(String.format("analogMinVolts = %s",
                    measured ? String.format("%.3f", minVolts[i]) : "--"));
            telemetry.addLine(String.format("analogMaxVolts = %s",
                    measured ? String.format("%.3f", maxVolts[i]) : "--"));
            telemetry.addLine(String.format("turnServoReversed = %b（順時針就改 %b）",
                    reversed, !reversed));
        }
        telemetry.update();
    }

    // =====================================================================
    // 8. 選 pod 的小工具
    // =====================================================================

    /** 選擇索引顯示文字（0 ~ 3 = pod 名稱，4 = ALL） */
    private static String selectName(int index, String[] podNames) {
        return index == kAllIndex ? "ALL（四顆）" : podNames[index];
    }

    /** 選擇索引往前 / 往後循環（0 ~ 4） */
    private static int cycle(int index, int step) {
        return ((index + step) % (kAllIndex + 1) + (kAllIndex + 1)) % (kAllIndex + 1);
    }

    /** 這顆 pod 是否在目前選擇範圍內 */
    private static boolean isSelected(int selectIndex, int podIndex) {
        return selectIndex == kAllIndex || selectIndex == podIndex;
    }
}
