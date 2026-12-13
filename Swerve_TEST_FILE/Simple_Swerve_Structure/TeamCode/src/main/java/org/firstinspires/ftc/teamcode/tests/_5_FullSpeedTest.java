package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;

/**
 * 測試 5：全速直線測速（用 Pinpoint 量實際車速，跟理論最高速比較）
 *
 *   四輪朝前，直接給驅動馬達「原始功率」（不經過前饋、不乘 cos、沒有電壓補償，
 *   跟 TeleOp 全推搖桿一樣），跑固定秒數後停車，顯示 Pinpoint 量到的速度。
 *   驅動馬達不需要接 encoder，速度全部來自 Pinpoint。
 *
 *   ! 要先跑完測試 1 ~ 4（伺服方向、offset、Pinpoint 方向、轉向 PID 都要正確，輪子才對得齊）。
 *   ! 全速 1.5 秒約跑 2 m 以上，車子放在場地一端、前方至少留 3 m；
 *   ! 方向每次交替（前 → 後 → 前 …），跑完不用搬車。
 *
 *   按鍵（START 之後）：
 *     A：開始一次測速
 *     B：中止，立刻停車
 *     dpad ↑ / ↓：功率 ±0.1（範圍 0.3 ~ 1.0）
 *     dpad ← / →：時間 ±0.5 s（範圍 1.0 ~ 2.0 s）
 *
 *   畫面結果（單位一律 m/s、m、s、V、deg）：
 *     - 最高速度、穩定速度（後半段平均）、到 90% 穩定速度的時間
 *     - 理論速度 = 功率 × kPhysicalMaxSpeedMetersPerSecond × (電池電壓 / 12 V)
 *     - 實測 / 理論 (%)：正常約 75 ~ 85%，明顯更低代表齒輪比 / RPM 設錯或機構太緊
 *     - 側向偏移、朝向偏移、各輪平均角度誤差：判斷輪子有沒有對正（offset）
 *
 * 檔案分區：
 *   1. 常數
 *   2. 欄位
 *   3. 主流程 runOpMode
 *   4. 硬體初始化
 *   5. 感測器讀取
 *   6. 按鍵處理
 *   7. 測速流程（狀態機）
 *   8. 結果計算
 *   9. Telemetry
 *   10. 工具方法
 *   11. 內部類別
 */
@TeleOp(name = "Test_5_FullSpeed", group = "Swerve Test")
public class _5_FullSpeedTest extends LinearOpMode {

    // =====================================================================
    // 1. 常數
    // =====================================================================

    private static final double kDefaultPower = 1.0;       // 範圍 0 ~ 1：預設全速
    private static final double kMinPower = 0.3;
    private static final double kMaxPower = 1.0;
    private static final double kPowerStep = 0.1;

    private static final double kDefaultRunSec = 1.5;      // 單位 s：預設跑多久
    private static final double kMinRunSec = 1.0;
    private static final double kMaxRunSec = 2.0;
    private static final double kRunSecStep = 0.5;

    private static final double kAlignSec = 0.5;           // 單位 s：開跑前輪子對齊 0° 的時間
    private static final double kMaxTravelMeters = 3.0;    // 單位 m：超過就提早停車（場地 3.66 m）
    private static final double kSteadyStartFraction = 0.5; // 後半段（0.5 ~ 1.0）的平均當成穩定速度
    private static final double kRiseFraction = 0.9;       // 到穩定速度 90% 的時間當成加速時間
    private static final int kMaxSamples = 1000;           // 最多記錄幾筆（2 s / 2 ms 也夠）

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    // 硬體
    private final SwerveModule[] modules = new SwerveModule[4];   // 順序 FL, FR, BL, BR
    private GoBildaPinpointDriver pinpoint = null;
    private VoltageSensor voltageSensor = null;

    // 感測器快取（每個 loop 讀一次）
    private double batteryVolts = 0.0;
    private boolean pinpointReady = false;
    private double xMeters = 0.0;
    private double yMeters = 0.0;
    private double headingRad = 0.0;
    private double forwardSpeedMps = 0.0;     // 機器人前方方向的速度（場地速度轉 -heading）

    // 設定
    private double testPower = kDefaultPower;
    private double runSec = kDefaultRunSec;

    // 狀態機
    private Phase phase = Phase.IDLE;
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private boolean nextForward = true;       // 下一次的方向（每次真的開動後切換）
    private double runPower = 0.0;            // 這次的帶正負號功率
    private double startXMeters = 0.0;
    private double startYMeters = 0.0;
    private double startHeadingRad = 0.0;
    private String message = "按 A 開始測速";

    // 量測紀錄（這次）
    private final double[] sampleTimeSec = new double[kMaxSamples];
    private final double[] sampleSpeedMps = new double[kMaxSamples];   // |前方速度|
    private int sampleCount = 0;
    private double voltsSum = 0.0;
    private final double[] angleErrorSumRad = new double[4];           // 各輪 |角度誤差| 累加
    private int angleErrorCount = 0;

    // 結果（上一次跑完的）
    private Result result = null;

    // 按鍵邊緣偵測：A, B, ↑, ↓, ←, →
    private final boolean[] lastButtons = new boolean[6];

    // =====================================================================
    // 3. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        // 3-1 建立硬體
        initHardware();

        // 3-2 INIT：只讀取、顯示，不出力
        while (opModeInInit()) {
            readSensors();
            handleSettingButtons();
            stopAll();
            showTelemetry();
        }

        // 3-3 START：Pinpoint 位置 / 朝向歸零（heading 0 = 車頭方向）
        if (pinpoint != null) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.METER, 0.0, 0.0, AngleUnit.RADIANS, 0.0));
        }

        // 3-4 主迴圈：讀感測器 → 按鍵 → 安全檢查 → 狀態機（狀態機最後才出力）
        while (opModeIsActive()) {
            readSensors();
            handleButtons();
            checkSafety();
            updateRun();
            showTelemetry();
        }

        // 3-5 結束一定停車
        stopAll();
    }

    // =====================================================================
    // 4. 硬體初始化
    // =====================================================================

    private void initHardware() {
        // 4-1 Bulk read 自動快取
        TestUtil.enableBulkRead(hardwareMap);

        // 4-2 四顆模組（直接用 DriveConstants.kAllPods，不建 SwerveSubsystem）
        for (int i = 0; i < 4; i++) {
            modules[i] = new SwerveModule(hardwareMap, DriveConstants.kAllPods[i]);
        }

        // 4-3 Pinpoint：設定跟 SwerveSubsystem.initGyro() 相同
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, GyroConstants.kPinpointName);
        if (pinpoint != null) {
            pinpoint.setEncoderResolution(GyroConstants.kPinpointPodType);
            pinpoint.setOffsets(GyroConstants.kPinpointXPodOffsetMm,
                    GyroConstants.kPinpointYPodOffsetMm, DistanceUnit.MM);
            pinpoint.setEncoderDirections(GyroConstants.kPinpointXPodDirection,
                    GyroConstants.kPinpointYPodDirection);
        }

        // 4-4 電壓感測器（跟 SwerveSubsystem 一樣取第一個）
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    // =====================================================================
    // 5. 感測器讀取
    // =====================================================================

    private void readSensors() {
        // 5-1 轉向編碼器（含合理檢查），每圈一次
        for (SwerveModule m : modules) m.update();

        // 5-2 電池電壓
        batteryVolts = voltageSensor.getVoltage();

        // 5-3 Pinpoint（距離一律用 METER，速度單位 m/s）
        pinpointReady = false;
        if (pinpoint == null) return;
        pinpoint.update();
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return;

        double x = pinpoint.getPosX(DistanceUnit.METER);
        double y = pinpoint.getPosY(DistanceUnit.METER);
        double h = pinpoint.getHeading(AngleUnit.RADIANS);
        double vxFieldMps = pinpoint.getVelX(DistanceUnit.METER);
        double vyFieldMps = pinpoint.getVelY(DistanceUnit.METER);
        // ! I2C 讀取失敗可能出現 NaN，這圈當成 Pinpoint 不可用
        if (!isFinite(x) || !isFinite(y) || !isFinite(h)
                || !isFinite(vxFieldMps) || !isFinite(vyFieldMps)) return;

        xMeters = x;
        yMeters = y;
        headingRad = h;

        // 5-4 場地速度轉到機器人座標（旋轉 -heading），取前方分量
        forwardSpeedMps = vxFieldMps * Math.cos(h) + vyFieldMps * Math.sin(h);
        pinpointReady = true;
    }

    // =====================================================================
    // 6. 按鍵處理
    // =====================================================================

    private void handleButtons() {
        boolean a = pressed(0, gamepad1.a);
        boolean b = pressed(1, gamepad1.b);

        // 6-1 B：中止（任何狀態都有效，最優先）
        if (b) {
            if (phase != Phase.IDLE) abortRun("B 中止");
            return;
        }

        // 6-2 閒置時才能改設定、開始
        if (phase != Phase.IDLE) return;
        handleSettingButtons();
        if (a) startRun();
    }

    /** dpad 調功率 / 時間（INIT 與閒置時都可以） */
    private void handleSettingButtons() {
        // 6-3 ↑ / ↓：功率
        if (pressed(2, gamepad1.dpad_up)) testPower = Math.min(kMaxPower, round1(testPower + kPowerStep));
        if (pressed(3, gamepad1.dpad_down)) testPower = Math.max(kMinPower, round1(testPower - kPowerStep));

        // 6-4 ← / →：時間
        if (pressed(4, gamepad1.dpad_left)) runSec = Math.max(kMinRunSec, runSec - kRunSecStep);
        if (pressed(5, gamepad1.dpad_right)) runSec = Math.min(kMaxRunSec, runSec + kRunSecStep);
    }

    // =====================================================================
    // 7. 測速流程（狀態機）
    // =====================================================================

    /** 開始一次：先進入對齊階段（還不會動） */
    private void startRun() {
        // 7-1 開始前檢查
        if (anyEncoderFault()) {
            message = "! 有 pod 編碼器 FAULT，不能開始";
            return;
        }
        if (!pinpointReady) {
            message = "! Pinpoint 不是 READY，不能開始";
            return;
        }

        // 7-2 進入對齊
        phase = Phase.ALIGN;
        phaseTimer.reset();
        message = "輪子對齊中";
    }

    /** 每圈呼叫一次：依狀態決定輸出（不在測速中一律停車） */
    private void updateRun() {
        switch (phase) {
            case ALIGN:
                updateAlign();
                break;
            case DRIVE:
                updateDrive();
                break;
            case IDLE:
            default:
                // ! 不在測速中，車子絕對不能動
                stopAll();
                break;
        }
    }

    /** 對齊：輪子轉到 0°、驅動功率 0 */
    private void updateAlign() {
        // 7-3-1 時間到 → 記錄起點、決定方向，開始跑
        if (phaseTimer.seconds() >= kAlignSec) {
            runPower = nextForward ? testPower : -testPower;
            nextForward = !nextForward;
            startXMeters = xMeters;
            startYMeters = yMeters;
            startHeadingRad = headingRad;
            resetRecord();
            phase = Phase.DRIVE;
            phaseTimer.reset();
            message = String.format("功率 %+.1f：跑 %.1f s 中", runPower, runSec);
            setAllPower(runPower);
            return;
        }

        // 7-3-2 還在對齊：功率 0，轉向伺服追 0°
        setAllPower(0.0);
    }

    /** 跑：給原始功率，記錄速度、電壓、角度誤差 */
    private void updateDrive() {
        double tSec = phaseTimer.seconds();

        // 7-4-1 記錄這圈（陣列滿了就不再記，時間到前不會發生）
        if (sampleCount < kMaxSamples) {
            sampleTimeSec[sampleCount] = tSec;
            sampleSpeedMps[sampleCount] = Math.abs(forwardSpeedMps);
            sampleCount++;
        }
        voltsSum += batteryVolts;
        for (int i = 0; i < 4; i++) {
            angleErrorSumRad[i] += Math.abs(modules[i].getAngleErrorRad());
        }
        angleErrorCount++;

        // 7-4-2 時間到 → 正常結束
        if (tSec >= runSec) {
            finishRun("完成");
            return;
        }

        // 7-4-3 距離上限 → 提早結束（結果仍計算，但時間比設定短）
        if (getTravelMeters() >= kMaxTravelMeters) {
            finishRun(String.format("! 到距離上限 %.1f m，提早停車（%.2f s）", kMaxTravelMeters, tSec));
            return;
        }

        // 7-4-4 輸出原始功率（輪子保持 0°）
        setAllPower(runPower);
    }

    /** 正常結束：停車、計算結果 */
    private void finishRun(String reason) {
        stopAll();
        phase = Phase.IDLE;
        message = reason;
        result = computeResult();

        // ! 速度方向跟功率相反：馬達方向或 Pinpoint 方向設定有問題
        if (result != null && result.signedForwardMeters * runPower < 0) {
            message = reason + "  ! 位移方向跟功率相反，檢查馬達 / Pinpoint 方向";
        }
    }

    /** 中止（B / 安全檢查）：立刻停車，不計算結果 */
    private void abortRun(String reason) {
        stopAll();
        phase = Phase.IDLE;
        message = "! 已中止：" + reason;
    }

    /** 測速中的安全檢查：任何一項不符合就立刻中止 */
    private void checkSafety() {
        if (phase == Phase.IDLE) return;

        // 7-5-1 編碼器 FAULT：輪向不可信
        if (anyEncoderFault()) {
            abortRun("pod 編碼器 FAULT");
            return;
        }

        // 7-5-2 Pinpoint 不可用：速度與距離都量不到，繼續跑可能撞牆
        if (!pinpointReady) {
            abortRun("Pinpoint 不是 READY");
        }
    }

    // =====================================================================
    // 8. 結果計算
    // =====================================================================

    private Result computeResult() {
        if (sampleCount == 0 || angleErrorCount == 0) return null;
        Result r = new Result();
        r.power = runPower;
        r.durationSec = sampleTimeSec[sampleCount - 1];

        // 8-1 最高速度
        for (int i = 0; i < sampleCount; i++) {
            r.peakSpeedMps = Math.max(r.peakSpeedMps, sampleSpeedMps[i]);
        }

        // 8-2 穩定速度：後半段平均
        double steadyFromSec = r.durationSec * kSteadyStartFraction;
        double sum = 0.0;
        int n = 0;
        for (int i = 0; i < sampleCount; i++) {
            if (sampleTimeSec[i] >= steadyFromSec) {
                sum += sampleSpeedMps[i];
                n++;
            }
        }
        r.steadySpeedMps = n > 0 ? sum / n : 0.0;

        // 8-3 到 90% 穩定速度的時間（-1 = 沒到）
        r.riseSec = -1.0;
        double riseTarget = r.steadySpeedMps * kRiseFraction;
        for (int i = 0; i < sampleCount; i++) {
            if (sampleSpeedMps[i] >= riseTarget) {
                r.riseSec = sampleTimeSec[i];
                break;
            }
        }

        // 8-4 理論速度：空轉速度 × 功率 × 電壓比例（關補償時功率 1 只拿得到電池電壓）
        r.avgVolts = voltsSum / angleErrorCount;
        r.theoryMps = Math.abs(runPower) * DriveConstants.kPhysicalMaxSpeedMetersPerSecond
                * (r.avgVolts / DriveConstants.kNominalVoltageVolts);
        r.ratioPercent = r.theoryMps > 0.0 ? r.steadySpeedMps / r.theoryMps * 100.0 : 0.0;

        // 8-5 位移：轉到「起點朝向」的機器人座標，前方 = 行走距離，側向 = 偏移
        double dx = xMeters - startXMeters;
        double dy = yMeters - startYMeters;
        double c = Math.cos(startHeadingRad);
        double s = Math.sin(startHeadingRad);
        r.signedForwardMeters = dx * c + dy * s;
        r.lateralMeters = -dx * s + dy * c;
        r.headingChangeRad = angleWrap(headingRad - startHeadingRad);

        // 8-6 各輪平均 |角度誤差|（rad，顯示時轉 deg）
        for (int i = 0; i < 4; i++) {
            r.avgAngleErrorRad[i] = angleErrorSumRad[i] / angleErrorCount;
        }
        return r;
    }

    // =====================================================================
    // 9. Telemetry（角度一律顯示 deg）
    // =====================================================================

    private void showTelemetry() {
        telemetry.addLine("A 開始  B 中止  ↑↓ 功率  ←→ 時間");
        telemetry.addLine(String.format("設定：功率 %.1f、時間 %.1f s、下一次往%s",
                testPower, runSec, nextForward ? "前" : "後"));
        telemetry.addLine("狀態：" + message);
        telemetry.addLine(String.format("電池 %.2f V   Pinpoint %s",
                batteryVolts, pinpoint == null ? "找不到" : (pinpointReady ? "READY" : "未就緒")));
        telemetry.addLine(String.format("目前速度 %.2f m/s", forwardSpeedMps));

        // 9-1 結果
        telemetry.addLine();
        if (result == null) {
            telemetry.addLine("== 尚無結果 ==");
        } else {
            Result r = result;
            telemetry.addLine(String.format("== 結果（功率 %+.1f，%.2f s）==", r.power, r.durationSec));
            telemetry.addLine(String.format("最高速度 %.2f m/s", r.peakSpeedMps));
            telemetry.addLine(String.format("穩定速度 %.2f m/s（後半段平均）", r.steadySpeedMps));
            telemetry.addLine(r.riseSec >= 0.0
                    ? String.format("到 90%% 時間 %.2f s", r.riseSec) : "到 90% 時間：未達到");
            telemetry.addLine(String.format("理論速度 %.2f m/s（%.2f V）", r.theoryMps, r.avgVolts));
            telemetry.addLine(String.format("實測 / 理論 %.0f%%（正常約 75 ~ 85%%）", r.ratioPercent));
            telemetry.addLine(String.format("行走 %.2f m  側向偏移 %+.3f m  朝向偏移 %+.1f°",
                    r.signedForwardMeters, r.lateralMeters, Math.toDegrees(r.headingChangeRad)));

            // 9-2 各輪角度誤差：offset 正確時應該都很小
            telemetry.addLine();
            telemetry.addLine("== 各輪平均 |角度誤差| ==");
            for (int i = 0; i < 4; i++) {
                telemetry.addLine(String.format("%s %.1f°", modules[i].getName(),
                        Math.toDegrees(r.avgAngleErrorRad[i])));
            }
            telemetry.addLine("* 角度誤差小、但側向 / 朝向偏移大 → offset 可能不準");
        }
        telemetry.update();
    }

    // =====================================================================
    // 10. 工具方法
    // =====================================================================

    /** 四輪朝 0°，給相同的原始功率（不乘 cos、不補償） */
    private void setAllPower(double power) {
        for (SwerveModule m : modules) m.setDesiredPower(0.0, power, false);
    }

    private void stopAll() {
        for (SwerveModule m : modules) m.stop();
    }

    private void resetRecord() {
        sampleCount = 0;
        voltsSum = 0.0;
        angleErrorCount = 0;
        for (int i = 0; i < 4; i++) angleErrorSumRad[i] = 0.0;
    }

    private double getTravelMeters() {
        return Math.hypot(xMeters - startXMeters, yMeters - startYMeters);
    }

    private boolean anyEncoderFault() {
        for (SwerveModule m : modules) {
            if (!m.isEncoderHealthy()) return true;
        }
        return false;
    }

    /** 按下瞬間才回傳 true */
    private boolean pressed(int index, boolean now) {
        boolean edge = now && !lastButtons[index];
        lastButtons[index] = now;
        return edge;
    }

    /** 四捨五入到小數 1 位（避免 0.1 累加出 0.30000000000000004） */
    private static double round1(double value) {
        return Math.round(value * 10.0) / 10.0;
    }

    /** 角度包到 -π ~ π（rad） */
    private static double angleWrap(double rad) {
        return Math.atan2(Math.sin(rad), Math.cos(rad));
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    // =====================================================================
    // 11. 內部類別
    // =====================================================================

    private enum Phase {
        IDLE,    // 停車，等 A
        ALIGN,   // 輪子對齊 0°，功率 0
        DRIVE    // 給原始功率跑固定時間
    }

    /** 一次測速的結果（速度 m/s、距離 m、時間 s、電壓 V、角度 rad） */
    private static final class Result {
        double power;
        double durationSec;
        double peakSpeedMps;
        double steadySpeedMps;
        double riseSec;
        double avgVolts;
        double theoryMps;
        double ratioPercent;
        double signedForwardMeters;
        double lateralMeters;
        double headingChangeRad;
        final double[] avgAngleErrorRad = new double[4];
    }
}
