package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;

/**
 * 測試 2：自動設定零點 offset（存進 Control Hub SharedPreferences）
 *        + 驅動馬達方向測試（四顆一起正轉）
 *
 *   ! 要先跑完測試 1，把電壓範圍填進 Constants 再跑這個（offset 依賴電壓範圍）。
 *   ! 測馬達方向前先把車架高，輪子離地。
 *
 *   用法：
 *     1. INIT（不用按 START）
 *     2. 四顆輪子都擺正朝前
 *     3. A：存成 offset（SharedPreferences，單位 rad，重開機也在）
 *        X：清除存檔，改回 Constants 的 FallbackOffsetDeg
 *     4. 存完後「角度」應接近 0°
 *     5. 想要備用值：把畫面上的 FallbackOffsetDeg 抄進 Constants
 *        （存檔存 rad、Constants 寫 deg；讀取時只在 SwerveModule.loadOffset() 換算一次）
 *   * 原本的 SwerveOffsetCalibration 已合併到這裡；電壓範圍 min / max 請用測試 1 量
 *     6. 按 START 後，按住 B：四顆驅動馬達一起正轉（放開就停）
 *        → 每顆輪子都應該「往前滾」；往後滾的那顆，
 *          把 Constants 的 kXxxDriveMotorReversed 反過來
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 主流程 runOpMode
 *   3. 按鍵處理
 *   4. 馬達方向測試
 *   5. Telemetry
 */
@TeleOp(name = "Test_2_AutoSetOffset", group = "Swerve Test")
public class _2_AutoSetOffset extends LinearOpMode {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // * 測試功率，架高空轉看得清楚就好，不用太大
    private static final double kDriveTestPower = 0.3;   // 範圍 0 ~ 1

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

        // 2-2 INIT 和 START 後都能存 / 清 offset；馬達測試只在 START 後
        while (!isStopRequested()) {
            for (SwerveModule m : modules) m.update(); // 更新角度快取（含合理檢查）
            handleButtons();
            runDriveTest();
            showTelemetry();
        }

        // 2-3 結束時確保馬達停下
        for (SwerveModule m : modules) m.stop();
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
    // 4. 馬達方向測試
    // =====================================================================

    /** 按住 B 時四顆驅動馬達一起正轉，放開就停 */
    private boolean isDriveTestActive() {
        // ! INIT 階段不出力（比賽規則：INIT 時機器不能動）
        return opModeIsActive() && gamepad1.b;
    }

    private void runDriveTest() {
        double power = isDriveTestActive() ? kDriveTestPower : 0.0;
        for (SwerveModule m : modules) m.runDriveOnly(power);
    }

    // =====================================================================
    // 5. Telemetry
    // =====================================================================

    private void showTelemetry() {
        telemetry.addLine("輪子擺正 → A 存檔   X 清除");
        telemetry.addLine(opModeIsActive()
                ? "按住 B：四顆驅動馬達正轉"
                : "按 START 後才能按住 B 測馬達方向");
        telemetry.addLine("狀態：" + lastAction);

        // 5-1 目前角度（存檔後應接近 0）
        telemetry.addLine();
        // * 顯示目前使用中的 offset 與來源：有存檔時 Constants 的備用值完全不會被讀
        for (SwerveModule m : modules) {
            String source = m.getOffsetSource() == SwerveModule.OffsetSource.PREFERENCES
                    ? "存檔" : "Constants";
            telemetry.addLine(String.format("%s 角度 %.1f°  offset %.1f°（%s）",
                    m.getName(), Math.toDegrees(m.getTurningPosition()),
                    Math.toDegrees(m.getOffsetRad()), source));
        }

        // 5-2 備用值（輪子擺正時的 raw 角度）
        telemetry.addLine();
        telemetry.addLine("== 備用值（可填 Constants）==");
        for (SwerveModule m : modules) {
            telemetry.addLine(String.format("%sFallbackOffsetDeg = %.1f",
                    TestUtil.constPrefix(m.getName()), Math.toDegrees(m.getRawAngleRad())));
        }

        // 5-3 馬達方向測試
        telemetry.addLine();
        telemetry.addLine("== 馬達方向（按住 B，輪子應往前滾）==");
        telemetry.addLine(isDriveTestActive()
                ? String.format("運轉中，功率 %.2f", kDriveTestPower) : "停止");
        for (int i = 0; i < 4; i++) {
            SwerveModule m = modules[i];
            // * 速度 > 0 代表編碼器方向跟馬達一致（Pedro / 里程計會用到）
            // ! 編碼器跟著 setDirection 一起翻，所以速度正負「不能」判斷輪子實際往哪滾，要用眼睛看
            telemetry.addLine(String.format("%s Reversed=%b  速度 %.2f m/s",
                    m.getName(), DriveConstants.kAllPods[i].driveMotorReversed,
                    m.getDriveVelocityMetersPerSecond()));
        }
        telemetry.addLine("往後滾的那顆 → 把 kXxxDriveMotorReversed 反過來");
        telemetry.update();
    }
}
