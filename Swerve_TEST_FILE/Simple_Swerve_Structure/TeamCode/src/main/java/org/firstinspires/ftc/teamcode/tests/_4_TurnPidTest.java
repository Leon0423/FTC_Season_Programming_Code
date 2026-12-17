package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.config.PidfGains;

/**
 * 測試 4：轉向 PIDF（用手把調）
 *
 *   只轉向、驅動馬達不出力。初始值從 Constants 讀，調好再抄回 Constants。
 *   * 備用：Swerve_PIDF_LiveTuner（網頁調參）不能用時，用手把在這裡調
 *   ! 要先跑完測試 1、2（方向、電壓、offset 都要正確），PID 才有意義。
 *
 *   按鍵：
 *     dpad ← / →：選 pod（FL / FR / BL / BR / ALL）
 *     dpad ↑ / ↓：選要調的增益（P / I / D / F）
 *     RB / LB    ：增益 + / −（按住 RT 時步進 ×10）
 *     A / B / Y / X：目標 0° / 90° / 180° / −90°
 *     START       ：自動在 0° ↔ 90° 來回切換（再按一次停止）
 *
 *   看什麼：
 *     到位時間：誤差第一次小於 2° 花幾秒（越短越好）
 *     過衝    ：衝過頭最多幾度（越小越好，太大就加 D 或降 P）
 *     誤差    ：停下來後剩幾度（一直有誤差就加 F 或 I）
 *
 *   ALL 模式：調的是 FL 的值，四顆一起套用。
 *
 * 檔案分區：
 *   1. 常數
 *   2. 欄位
 *   3. 主流程 runOpMode
 *   4. 按鍵處理
 *   5. 控制輸出
 *   6. 量測（到位時間、過衝）
 *   7. Telemetry
 *   8. 工具方法
 */
@TeleOp(name = "Test_4_TurnPID", group = "Swerve Test")
public class _4_TurnPidTest extends LinearOpMode {

    // =====================================================================
    // 1. 常數
    // =====================================================================

    private static final String[] kGainNames = {"P", "I", "D", "F"};
    private static final double[] kGainSteps = {0.01, 0.01, 0.001, 0.01};  // 單位見 PidfGains
    private static final double kReachDeg = 2.0;      // 單位 deg：誤差小於此值算到位
    private static final double kSwingSec = 1.5;      // 單位 s：自動來回的切換間隔
    private static final double kSwingDeg = 90.0;     // 單位 deg：自動來回的角度

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private final SwerveModule[] modules = new SwerveModule[4];   // 順序 FL, FR, BL, BR
    private final String[] podNames = new String[4];
    private final double[][] gains = new double[4][4];             // [pod][P, I, D, F]

    private int selectIndex = 0;
    private int gainIndex = 0;
    private double targetRad = 0.0;
    private boolean autoSwing = false;
    private final ElapsedTime swingTimer = new ElapsedTime();

    // 量測
    private final ElapsedTime moveTimer = new ElapsedTime();
    private final double[] startSign = new double[4];       // 換目標瞬間的誤差方向
    private final double[] reachSec = new double[4];        // 單位 s：-1 = 還沒到位
    private final double[] overshootRad = new double[4];    // 單位 rad
    private final double[] errorRad = new double[4];        // 單位 rad

    // 按鍵邊緣偵測
    private final boolean[] lastButtons = new boolean[11];

    // =====================================================================
    // 3. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        // 3-1 建立模組，增益從 Constants 讀
        SwerveSubsystem.enableBulkRead(hardwareMap);
        for (int i = 0; i < 4; i++) {
            modules[i] = new SwerveModule(hardwareMap, DriveConstants.kAllPods[i]);
            podNames[i] = modules[i].getName();
            PidfGains g = modules[i].getTurnPidf();
            gains[i] = new double[]{g.kP, g.kI, g.kD, g.kF};
        }

        // 3-2 INIT：只顯示
        while (opModeInInit()) {
            updateModules();
            updateMeasure();
            showTelemetry();
        }

        // 3-3 START 後才出力
        setTarget(0.0);
        while (opModeIsActive()) {
            updateModules();
            handleButtons();
            updateAutoSwing();
            applyOutput();
            updateMeasure();
            showTelemetry();
        }
        for (SwerveModule m : modules) m.stop();
    }

    // =====================================================================
    // 4. 按鍵處理
    // =====================================================================

    private void handleButtons() {
        // 4-1 選 pod（換 pod 時先讓原本的停下）
        if (pressed(0, gamepad1.dpad_right)) changeSelect(+1);
        if (pressed(1, gamepad1.dpad_left)) changeSelect(-1);

        // 4-2 選增益
        if (pressed(2, gamepad1.dpad_down)) gainIndex = (gainIndex + 1) % 4;
        if (pressed(3, gamepad1.dpad_up)) gainIndex = (gainIndex + 3) % 4;

        // 4-3 增益 + / −
        double step = kGainSteps[gainIndex] * (gamepad1.right_trigger > 0.5 ? 10.0 : 1.0);
        if (pressed(4, gamepad1.right_bumper)) changeGain(+step);
        if (pressed(5, gamepad1.left_bumper)) changeGain(-step);

        // 4-4 目標角度
        if (pressed(6, gamepad1.a)) setTarget(0.0);
        if (pressed(7, gamepad1.b)) setTarget(Math.toRadians(90.0));
        if (pressed(8, gamepad1.y)) setTarget(Math.toRadians(180.0));
        if (pressed(9, gamepad1.x)) setTarget(Math.toRadians(-90.0));

        // 4-5 自動來回
        if (pressed(10, gamepad1.start)) {
            autoSwing = !autoSwing;
            swingTimer.reset();
        }
    }

    private void changeSelect(int step) {
        for (SwerveModule m : modules) m.stop();
        selectIndex = TestUtil.cycle(selectIndex, step);
        setTarget(targetRad);
    }

    /** 改目前選擇的增益（ALL 模式以 FL 為準，四顆一起套用） */
    private void changeGain(double delta) {
        int base = selectIndex == TestUtil.kAllIndex ? 0 : selectIndex;
        double value = Math.max(0.0, gains[base][gainIndex] + delta);
        if (gainIndex == 3) value = Math.min(value, 1.0);   // ! F 範圍 0 ~ 1

        for (int i = 0; i < 4; i++) {
            if (!TestUtil.isSelected(selectIndex, i)) continue;
            gains[i] = gains[base].clone();
            gains[i][gainIndex] = value;
            modules[i].setTurnPidf(new PidfGains(gains[i][0], gains[i][1], gains[i][2], gains[i][3]));
        }
    }

    private void updateAutoSwing() {
        if (!autoSwing || swingTimer.seconds() < kSwingSec) return;
        swingTimer.reset();
        setTarget(Math.abs(targetRad) < 1e-6 ? Math.toRadians(kSwingDeg) : 0.0);
    }

    // =====================================================================
    // 5. 控制輸出
    // =====================================================================

    private void applyOutput() {
        for (int i = 0; i < 4; i++) {
            if (TestUtil.isSelected(selectIndex, i)) modules[i].runTurnOnly(targetRad);
            else modules[i].stop();
        }
    }

    // =====================================================================
    // 6. 量測
    // =====================================================================

    /** 換目標：重設到位時間與過衝 */
    private void setTarget(double newTargetRad) {
        targetRad = newTargetRad;
        moveTimer.reset();
        for (int i = 0; i < 4; i++) {
            startSign[i] = Math.signum(currentError(i));
            reachSec[i] = -1.0;
            overshootRad[i] = 0.0;
        }
    }

    private void updateMeasure() {
        for (int i = 0; i < 4; i++) {
            errorRad[i] = currentError(i);

            // 6-1 到位時間：第一次誤差小於門檻
            if (reachSec[i] < 0 && Math.abs(errorRad[i]) < Math.toRadians(kReachDeg)) {
                reachSec[i] = moveTimer.seconds();
            }

            // 6-2 過衝：誤差方向跟一開始相反的最大值
            overshootRad[i] = Math.max(overshootRad[i], -errorRad[i] * startSign[i]);
        }
    }

    private double currentError(int i) {
        return SwerveModule.angleWrap(targetRad - modules[i].getTurningPosition());
    }

    // =====================================================================
    // 7. Telemetry
    // =====================================================================

    private void showTelemetry() {
        int base = selectIndex == TestUtil.kAllIndex ? 0 : selectIndex;

        telemetry.addLine("←/→ pod  ↑/↓ 增益  RB/LB ±（RT ×10）");
        telemetry.addLine("A 0°  B 90°  Y 180°  X -90°  START 自動");
        telemetry.addLine(String.format("選擇：%s   目標 %.0f°%s",
                TestUtil.selectName(selectIndex, podNames), Math.toDegrees(targetRad),
                autoSwing ? "（自動）" : ""));

        // 7-1 增益（游標標出目前要調的）
        telemetry.addLine();
        for (int g = 0; g < 4; g++) {
            telemetry.addLine(String.format("%s %s = %.4f",
                    g == gainIndex ? ">" : "  ", kGainNames[g], gains[base][g]));
        }

        // 7-2 量測結果
        telemetry.addLine();
        for (int i = 0; i < 4; i++) {
            if (!TestUtil.isSelected(selectIndex, i)) continue;
            telemetry.addLine(String.format("%s 誤差 %.1f°  到位 %s  過衝 %.1f°",
                    podNames[i], Math.toDegrees(errorRad[i]),
                    reachSec[i] < 0 ? "--" : String.format("%.2fs", reachSec[i]),
                    Math.toDegrees(overshootRad[i])));
        }

        // 7-3 要填的值
        telemetry.addLine();
        telemetry.addLine("== 填進 Constants DriveConstants 2-6 ==");
        for (int i = 0; i < 4; i++) {
            if (!TestUtil.isSelected(selectIndex, i)) continue;
            telemetry.addLine(String.format("%s：new PidfGains(%.4f, %.4f, %.4f, %.4f)",
                    podNames[i],
                    gains[i][0], gains[i][1], gains[i][2], gains[i][3]));
        }
        telemetry.update();
    }

    // =====================================================================
    // 8. 工具方法
    // =====================================================================

    /** 每個 loop 讀一次四顆轉向編碼器，要在控制和量測之前 */
    private void updateModules() {
        for (SwerveModule m : modules) m.update();
    }

    /** 按下瞬間才回傳 true */
    private boolean pressed(int id, boolean now) {
        boolean result = now && !lastButtons[id];
        lastButtons[id] = now;
        return result;
    }
}
