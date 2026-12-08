package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;

/**
 * Swerve pod 校正工具（量電壓範圍 + 存零點 offset）
 *
 *   注意：這個 OpMode 不會出力，輪子要用手轉。
 *
 *   用法：
 *     1. 量電壓範圍：每顆輪子用手慢慢轉一整圈以上，
 *        把 minV / maxV 抄到 Constants 的 k...AnalogMinVolts / k...AnalogMaxVolts，
 *        重新部署後再做第 2 步（offset 依賴正確的電壓範圍）
 *     2. 存 offset：四顆輪子都擺正朝前 → 按 A，存進 Control Hub Saved Preferences
 *        也可以把顯示的 raw (deg) 抄到 Constants 的 k...FallbackOffsetDeg 當備用值
 *
 *   按鍵：
 *     A：四顆 pod 目前方向存成 offset（Saved Preferences，單位 rad）
 *     B：刪除四顆 pod 的存檔，改回 Constants 備用值
 *     X：重設 minV / maxV 紀錄
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 主流程 runOpMode
 *   3. 按鍵處理
 *   4. Telemetry
 *   5. 工具方法
 */
@TeleOp(name = "Swerve_OffsetCalibration", group = "Swerve")
public class SwerveOffsetCalibration extends LinearOpMode {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private final SwerveModule[] modules = new SwerveModule[4];   // 順序 FL, FR, BL, BR
    private final double[] minSeenVolts = new double[4];          // 單位 V：看過的最低電壓
    private final double[] maxSeenVolts = new double[4];          // 單位 V：看過的最高電壓

    private boolean lastA = false;   // 上一個 loop 的按鍵狀態（偵測按下瞬間）
    private boolean lastB = false;
    private boolean lastX = false;
    private String lastAction = "（無）";

    // =====================================================================
    // 2. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        // 2-1 Bulk read 自動快取
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // 2-2 建立四顆模組（會自動讀取 offset：Saved Preferences 優先，找不到用 Constants）
        for (int i = 0; i < 4; i++) {
            modules[i] = new SwerveModule(hardwareMap, DriveConstants.kAllPods[i]);
        }
        resetVoltageRange();

        // 2-3 INIT 和 START 之後都可以操作，直到按 STOP
        while (!isStopRequested()) {
            for (SwerveModule m : modules) m.update(); // 更新角度快取（含合理檢查）
            updateVoltageRange();
            handleButtons();
            showTelemetry();
        }
    }

    // =====================================================================
    // 3. 按鍵處理
    // =====================================================================

    private void handleButtons() {
        // 3-1 A：存 offset
        if (gamepad1.a && !lastA) {
            int okCount = 0;
            for (SwerveModule module : modules) {
                if (module.saveCurrentAsOffset()) okCount++;
            }
            lastAction = "A：已存 offset（" + okCount + "/4 成功）";
        }

        // 3-2 B：刪除存檔
        if (gamepad1.b && !lastB) {
            for (SwerveModule module : modules) {
                module.clearSavedOffset();
            }
            lastAction = "B：已刪除存檔，改用 Constants 備用值";
        }

        // 3-3 X：重設電壓紀錄
        if (gamepad1.x && !lastX) {
            resetVoltageRange();
            lastAction = "X：已重設 minV / maxV";
        }

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
    }

    // =====================================================================
    // 4. Telemetry（角度一律顯示 deg）
    // =====================================================================

    private void showTelemetry() {
        telemetry.addLine("A=存 offset  B=刪除存檔  X=重設 min/max");
        telemetry.addData("上一個動作", lastAction);

        for (int i = 0; i < 4; i++) {
            SwerveModule m = modules[i];
            String n = m.getName();
            telemetry.addLine();
            telemetry.addData(n + " 電壓", "%.3f V  (minV=%.3f, maxV=%.3f)",
                    m.getEncoderVolts(), minSeenVolts[i], maxSeenVolts[i]);
            telemetry.addData(n + " raw", "%.1f°", Math.toDegrees(m.getRawAngleRad()));
            telemetry.addData(n + " offset", "%.1f° (%s)",
                    Math.toDegrees(m.getOffsetRad()), m.getOffsetSource());
            telemetry.addData(n + " 角度", "%.1f°（擺正時應接近 0）",
                    Math.toDegrees(m.getTurningPosition()));
        }
        telemetry.update();
    }

    // =====================================================================
    // 5. 工具方法
    // =====================================================================

    /** 更新看過的最低 / 最高電壓 */
    private void updateVoltageRange() {
        for (int i = 0; i < 4; i++) {
            double volts = modules[i].getEncoderVolts();
            minSeenVolts[i] = Math.min(minSeenVolts[i], volts);
            maxSeenVolts[i] = Math.max(maxSeenVolts[i], volts);
        }
    }

    /** 重設電壓紀錄（min 從最大值開始、max 從最小值開始） */
    private void resetVoltageRange() {
        for (int i = 0; i < 4; i++) {
            minSeenVolts[i] = Double.MAX_VALUE;
            maxSeenVolts[i] = -Double.MAX_VALUE;
        }
    }
}
