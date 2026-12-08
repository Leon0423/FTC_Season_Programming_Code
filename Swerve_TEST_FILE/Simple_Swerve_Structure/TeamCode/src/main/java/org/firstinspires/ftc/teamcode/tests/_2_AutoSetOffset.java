package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;

/**
 * 測試 2：自動設定零點 offset（存進 Control Hub SharedPreferences）
 *
 *   這個 OpMode 不會出力，輪子用手擺。
 *   ! 要先跑完測試 1，把電壓範圍填進 Constants 再跑這個（offset 依賴電壓範圍）。
 *
 *   用法：
 *     1. INIT（不用按 START）
 *     2. 四顆輪子都擺正朝前
 *     3. A：存成 offset（SharedPreferences，單位 rad，重開機也在）
 *        X：清除存檔，改回 Constants 的 FallbackOffsetDeg
 *     4. 存完後「角度」應接近 0°
 *     5. 想要備用值：把畫面上的 FallbackOffsetDeg 抄進 Constants
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 主流程 runOpMode
 *   3. 按鍵處理
 *   4. Telemetry
 */
@TeleOp(name = "Test_2_AutoSetOffset", group = "Swerve Test")
public class _2_AutoSetOffset extends LinearOpMode {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private final SwerveModule[] modules = new SwerveModule[4];   // 順序 FL, FR, BL, BR
    private boolean lastA = false;
    private boolean lastX = false;
    private String lastAction = "（無）";

    // =====================================================================
    // 2. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        // 2-1 建立模組（會自動讀 offset：SharedPreferences 優先，沒有就用 Constants）
        TestUtil.enableBulkRead(hardwareMap);
        for (int i = 0; i < 4; i++) {
            modules[i] = new SwerveModule(hardwareMap, DriveConstants.kAllPods[i]);
        }

        // 2-2 INIT 和 START 後都能操作
        while (!isStopRequested()) {
            for (SwerveModule m : modules) m.update(); // 更新角度快取（含合理檢查）
            handleButtons();
            showTelemetry();
        }
    }

    // =====================================================================
    // 3. 按鍵處理
    // =====================================================================

    private void handleButtons() {
        // 3-1 A：目前方向存成 offset
        if (gamepad1.a && !lastA) {
            int okCount = 0;
            for (SwerveModule m : modules) {
                if (m.saveCurrentAsOffset()) okCount++;
            }
            lastAction = "已存檔 " + okCount + "/4";
        }

        // 3-2 X：清除存檔
        if (gamepad1.x && !lastX) {
            for (SwerveModule m : modules) m.clearSavedOffset();
            lastAction = "已清除，改用 Constants";
        }

        lastA = gamepad1.a;
        lastX = gamepad1.x;
    }

    // =====================================================================
    // 4. Telemetry
    // =====================================================================

    private void showTelemetry() {
        telemetry.addLine("輪子擺正 → A 存檔   X 清除");
        telemetry.addLine("狀態：" + lastAction);

        // 4-1 目前角度（存檔後應接近 0）
        telemetry.addLine();
        for (SwerveModule m : modules) {
            String source = m.getOffsetSource() == SwerveModule.OffsetSource.PREFERENCES
                    ? "存檔" : "Constants";
            telemetry.addLine(String.format("%s 角度 %.1f°（%s）",
                    m.getName(), Math.toDegrees(m.getTurningPosition()), source));
        }

        // 4-2 備用值（輪子擺正時的 raw 角度）
        telemetry.addLine();
        telemetry.addLine("== 備用值（可填 Constants）==");
        for (SwerveModule m : modules) {
            telemetry.addLine(String.format("%sFallbackOffsetDeg = %.1f",
                    TestUtil.constPrefix(m.getName()), Math.toDegrees(m.getRawAngleRad())));
        }
        telemetry.update();
    }
}
