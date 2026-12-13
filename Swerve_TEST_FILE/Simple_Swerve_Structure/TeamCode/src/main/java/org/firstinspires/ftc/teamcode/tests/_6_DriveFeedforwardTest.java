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
 * 測試 6：驅動前饋 kS / kV 量測（計畫 0-b）
 *
 *   四輪朝前，直接給驅動馬達「原始功率」（不經過前饋、不乘 cos、沒有電壓補償），
 *   等速度穩定後用 Pinpoint 量平均速度，同時記錄電池電壓。
 *   每筆換算成等效 12 V 功率：p12 = |p| × V / 12，
 *   再做線性回歸 p12 = kS + kV · v，結果抄回 DriveConstants 2-7-2。
 *
 *   ! 要先跑完測試 1 ~ 4（方向、offset、轉向 PID、Pinpoint 方向都要正確）。
 *   ! 場地 144 in ≈ 3.66 m：每段最多跑 kMaxTravelMeters，方向每段交替（前 → 後 → 前 …），
 *   ! 車子放在場地中間、前後都要留空間。
 *
 *   按鍵（START 之後）：
 *     A：跑下一個功率（第一次按 = 開始）
 *     X：重跑上一個功率
 *     B：中止，立刻停車
 *
 *   流程（每段）：
 *     1. 輪子轉到 0°、功率 0，保持 kAlignSec 讓輪子對齊
 *     2. 給功率加速，前 kIgnoreSec 不看
 *     3. 每 kSteadyCheckSec 比一次平均速度，變化小於 kSteadyToleranceMps 算穩定
 *     4. 穩定後量 kMeasureSec 的平均速度與平均電壓 → 記一筆
 *     5. 跑超過 kMaxTravelMeters 就提早結束（量測時間夠才記錄）
 *
 * 檔案分區：
 *   1. 常數
 *   2. 欄位
 *   3. 主流程 runOpMode
 *   4. 硬體初始化
 *   5. 感測器讀取
 *   6. 按鍵處理
 *   7. 單段量測流程（狀態機）
 *   8. 回歸計算
 *   9. Telemetry
 *   10. 工具方法
 *   11. 內部類別
 */
@TeleOp(name = "Test_6_DriveFeedforward", group = "Swerve Test")
public class _6_DriveFeedforwardTest extends LinearOpMode {

    // =====================================================================
    // 1. 常數
    // =====================================================================

    // * 要測的原始功率（範圍 0 ~ 1），可自行增減；高功率跑不到穩定就刪掉
    private static final double[] kPowers = {0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8};

    private static final double kAlignSec = 0.5;             // 單位 s：開跑前輪子對齊 0° 的時間
    private static final double kIgnoreSec = 0.4;            // 單位 s：加速初期不判斷穩定
    private static final double kSteadyCheckSec = 0.15;      // 單位 s：穩定判斷的比較區間
    private static final double kSteadyToleranceMps = 0.03;  // 單位 m/s：相鄰兩區間平均速度差小於此值算穩定
    private static final double kMeasureSec = 0.5;           // 單位 s：穩定後的量測時間
    private static final double kMinMeasureSec = 0.2;        // 單位 s：撞到距離上限時，量測至少要這麼久才記錄
    private static final double kMaxTravelMeters = 1.5;      // 單位 m：每段最多行走距離（場地 3.66 m）
    private static final double kMaxRunSec = 5.0;            // 單位 s：每段最長時間（卡住沒前進時的保險）
    private static final double kMinRSquared = 0.95;         // 回歸 R² 低於此值顯示警告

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

    // 狀態機
    private Phase phase = Phase.IDLE;
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime driveTimer = new ElapsedTime();   // 從開始加速算起（量測階段不重設）
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double dtSec = 0.0;
    private int nextIndex = 0;                // A 要跑的功率索引
    private int runIndex = -1;                // 目前 / 上一段的功率索引（-1 = 還沒跑過）
    private boolean nextForward = true;       // 下一段的方向（每次真的開動後切換）
    private double runPower = 0.0;            // 目前這段的帶正負號功率
    private double startXMeters = 0.0;
    private double startYMeters = 0.0;
    private double travelMeters = 0.0;
    private String message = "按 A 開始第一段";

    // 穩定判斷
    private double chunkSec = 0.0;
    private double chunkSpeedSumMps = 0.0;
    private int chunkCount = 0;
    private double prevChunkAvgMps = Double.NaN;

    // 量測累加
    private double measureSpeedSumMps = 0.0;
    private double measureVoltsSum = 0.0;
    private int measureCount = 0;

    // 結果（索引對應 kPowers）
    private final boolean[] sampleValid = new boolean[kPowers.length];
    private final double[] sampleSpeedMps = new double[kPowers.length];    // |平均速度|
    private final double[] sampleVolts = new double[kPowers.length];       // 平均電池電壓
    private final double[] samplePower12 = new double[kPowers.length];     // 等效 12 V 功率
    private final boolean[] sampleForward = new boolean[kPowers.length];
    private double[] fit = null;              // {kS, kV, R²}；樣本不足時為 null

    // 按鍵邊緣偵測
    private final boolean[] lastButtons = new boolean[3];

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
            stopAll();
            showTelemetry();
        }

        // 3-3 START：Pinpoint 位置 / 朝向歸零（heading 0 = 車頭方向）
        if (pinpoint != null) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.METER, 0.0, 0.0, AngleUnit.RADIANS, 0.0));
        }
        loopTimer.reset();

        // 3-4 主迴圈
        while (opModeIsActive()) {
            // 3-4-1 本圈 dt
            dtSec = loopTimer.seconds();
            loopTimer.reset();

            // 3-4-2 讀感測器 → 按鍵 → 安全檢查 → 狀態機（狀態機最後才出力）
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

        // 4-3 Pinpoint：設定跟 SwerveSubsystem.initGyro() 9-1-1 完全相同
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

        // 5-3 Pinpoint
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
        boolean x = pressed(1, gamepad1.x);
        boolean b = pressed(2, gamepad1.b);

        // 6-1 B：中止（任何狀態都有效，最優先）
        if (b) {
            if (phase != Phase.IDLE) abortRun("B 中止");
            return;
        }

        // 6-2 A / X：只有閒置時才能開始新的一段
        if (phase != Phase.IDLE) return;
        if (a) {
            if (nextIndex >= kPowers.length) {
                message = "全部功率都跑完了（X 可重跑最後一段）";
            } else {
                startRun(nextIndex);
            }
        } else if (x) {
            if (runIndex < 0) {
                message = "還沒跑過，先按 A";
            } else {
                startRun(runIndex);
            }
        }
    }

    // =====================================================================
    // 7. 單段量測流程（狀態機）
    // =====================================================================

    /** 開始一段：先進入對齊階段（還不會動） */
    private void startRun(int index) {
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
        runIndex = index;
        phase = Phase.ALIGN;
        phaseTimer.reset();
        message = String.format("功率 %.2f：輪子對齊中", kPowers[index]);
    }

    /** 每圈呼叫一次：依狀態決定輸出（不在量測中一律停車） */
    private void updateRun() {
        switch (phase) {
            case ALIGN:
                updateAlign();
                break;
            case ACCEL:
            case MEASURE:
                updateDrive();
                break;
            case IDLE:
            default:
                // ! 不在量測中，車子絕對不能動
                stopAll();
                break;
        }
    }

    /** 對齊：輪子轉到 0°、驅動功率 0 */
    private void updateAlign() {
        // 7-3-1 時間到 → 記錄起點、決定方向，開始加速
        if (phaseTimer.seconds() >= kAlignSec) {
            runPower = nextForward ? kPowers[runIndex] : -kPowers[runIndex];
            nextForward = !nextForward;
            startXMeters = xMeters;
            startYMeters = yMeters;
            travelMeters = 0.0;
            resetAccumulators();
            phase = Phase.ACCEL;
            phaseTimer.reset();
            driveTimer.reset();
            message = String.format("功率 %+.2f：加速中", runPower);
            setAllPower(runPower);
            return;
        }

        // 7-3-2 還在對齊：功率 0，轉向伺服追 0°
        setAllPower(0.0);
    }

    /** 加速 / 量測：給原始功率，判斷穩定、累加量測值 */
    private void updateDrive() {
        // 7-4-1 距離上限：跑太遠就結束（量測時間夠才記錄）
        travelMeters = Math.hypot(xMeters - startXMeters, yMeters - startYMeters);
        if (travelMeters >= kMaxTravelMeters) {
            double measuredSec = phase == Phase.MEASURE ? phaseTimer.seconds() : 0.0;
            if (measuredSec >= kMinMeasureSec && measureCount > 0) {
                finishRun(true, String.format("到距離上限，量測 %.2f s 已記錄", measuredSec));
            } else {
                finishRun(false, "! 到距離上限還沒穩定，未記錄（降低功率或加大距離）");
            }
            return;
        }

        // 7-4-2 加速中：忽略初期，之後每個區間比一次平均速度
        if (phase == Phase.ACCEL) {
            if (phaseTimer.seconds() >= kIgnoreSec) {
                chunkSec += dtSec;
                chunkSpeedSumMps += forwardSpeedMps;
                chunkCount++;
                if (chunkSec >= kSteadyCheckSec && chunkCount > 0) {
                    double chunkAvgMps = chunkSpeedSumMps / chunkCount;
                    boolean steady = isFinite(prevChunkAvgMps)
                            && Math.abs(chunkAvgMps - prevChunkAvgMps) < kSteadyToleranceMps;
                    prevChunkAvgMps = chunkAvgMps;
                    chunkSec = 0.0;
                    chunkSpeedSumMps = 0.0;
                    chunkCount = 0;
                    if (steady) {
                        phase = Phase.MEASURE;
                        phaseTimer.reset();
                        message = String.format("功率 %+.2f：速度穩定，量測中", runPower);
                    }
                }
            }
        } else {
            // 7-4-3 量測中：累加速度與電壓
            measureSpeedSumMps += forwardSpeedMps;
            measureVoltsSum += batteryVolts;
            measureCount++;
            if (phaseTimer.seconds() >= kMeasureSec) {
                finishRun(true, "量測完成");
                return;
            }
        }

        // 7-4-4 輸出原始功率（輪子保持 0°）
        setAllPower(runPower);
    }

    /** 正常結束一段：停車、記錄、往下一個功率 */
    private void finishRun(boolean record, String reason) {
        stopAll();
        phase = Phase.IDLE;
        message = reason;

        // 7-5-1 記錄樣本
        if (record) {
            double avgSpeedMps = measureSpeedSumMps / measureCount;
            double avgVolts = measureVoltsSum / measureCount;
            sampleValid[runIndex] = true;
            sampleSpeedMps[runIndex] = Math.abs(avgSpeedMps);
            sampleVolts[runIndex] = avgVolts;
            samplePower12[runIndex] =
                    Math.abs(runPower) * avgVolts / DriveConstants.kNominalVoltageVolts;
            sampleForward[runIndex] = runPower > 0;

            // ! 速度方向跟功率相反：馬達方向或 Pinpoint 方向設定有問題
            if (avgSpeedMps * runPower < 0) {
                message = reason + "  ! 速度方向跟功率相反，檢查馬達 / Pinpoint 方向";
            }
            fit = fitLine();
        }

        // 7-5-2 A 往下一個功率（成功或未記錄都往下；X 可重跑）
        nextIndex = runIndex + 1;
    }

    /** 中止（B / 安全檢查）：立刻停車，不記錄、不往下 */
    private void abortRun(String reason) {
        stopAll();
        phase = Phase.IDLE;
        message = "! 已中止：" + reason;
    }

    /** 量測中的安全檢查：任何一項不符合就立刻中止 */
    private void checkSafety() {
        if (phase == Phase.IDLE) return;

        // 7-6-1 編碼器 FAULT：輪向不可信
        if (anyEncoderFault()) {
            abortRun("pod 編碼器 FAULT");
            return;
        }

        // 7-6-2 Pinpoint 不可用：速度與距離都量不到
        if (!pinpointReady) {
            abortRun("Pinpoint 不是 READY");
            return;
        }

        // 7-6-3 跑太久（卡住、打滑）
        if ((phase == Phase.ACCEL || phase == Phase.MEASURE) && driveTimer.seconds() > kMaxRunSec) {
            abortRun("超過最長時間（是否卡住？）");
        }
    }

    // =====================================================================
    // 8. 回歸計算
    // =====================================================================

    /** 用目前所有有效樣本做 p12 = kS + kV · v 回歸 */
    private double[] fitLine() {
        double[] speedsMps = new double[kPowers.length];
        double[] power12 = new double[kPowers.length];
        int n = 0;
        for (int i = 0; i < kPowers.length; i++) {
            if (!sampleValid[i]) continue;
            speedsMps[n] = sampleSpeedMps[i];
            power12[n] = samplePower12[i];
            n++;
        }
        return linearRegression(speedsMps, power12, n);
    }

    /**
     * 最小平方法直線回歸 y = intercept + slope · x（純數學，方便驗證）
     *
     * @param xs 自變數（這裡是速度 m/s）
     * @param ys 應變數（這裡是等效 12 V 功率）
     * @param n  只用前 n 筆
     * @return {intercept, slope, R²}；n < 2 或 x 全部相同時回傳 null
     */
    private static double[] linearRegression(double[] xs, double[] ys, int n) {
        if (n < 2) return null;

        // 8-1 平均
        double sumX = 0.0;
        double sumY = 0.0;
        for (int i = 0; i < n; i++) {
            sumX += xs[i];
            sumY += ys[i];
        }
        double meanX = sumX / n;
        double meanY = sumY / n;

        // 8-2 斜率 = Sxy / Sxx
        double sxx = 0.0;
        double sxy = 0.0;
        double syy = 0.0;
        for (int i = 0; i < n; i++) {
            double dx = xs[i] - meanX;
            double dy = ys[i] - meanY;
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }
        if (sxx <= 1e-12) return null;
        double slope = sxy / sxx;
        double intercept = meanY - slope * meanX;

        // 8-3 R² = 1 − 殘差平方和 / 總平方和
        double ssRes = 0.0;
        for (int i = 0; i < n; i++) {
            double r = ys[i] - (intercept + slope * xs[i]);
            ssRes += r * r;
        }
        double rSquared = syy > 1e-12 ? 1.0 - ssRes / syy : 1.0;

        return new double[]{intercept, slope, rSquared};
    }

    // =====================================================================
    // 9. Telemetry
    // =====================================================================

    private void showTelemetry() {
        // 9-1 按鍵與狀態
        telemetry.addLine("A 下一段  X 重跑上一段  B 中止");
        telemetry.addLine("狀態：" + phaseText() + "    " + message);
        telemetry.addLine(String.format("下一段：%s  方向 %s",
                nextIndex < kPowers.length ? String.format("%.2f", kPowers[nextIndex]) : "（全部完成）",
                nextForward ? "前進" : "後退"));

        // 9-2 即時量測
        telemetry.addLine();
        telemetry.addLine(String.format("電池 %.2f V   Pinpoint %s",
                batteryVolts, pinpoint == null ? "! 找不到" : pinpoint.getDeviceStatus().toString()));
        telemetry.addLine(String.format("前方速度 %.3f m/s   朝向 %.1f°   本段距離 %.2f / %.2f m",
                forwardSpeedMps, Math.toDegrees(headingRad), travelMeters, kMaxTravelMeters));
        if (anyEncoderFault()) {
            telemetry.addLine("! 有 pod 編碼器 FAULT：" + faultNames());
        }

        // 9-3 樣本表
        telemetry.addLine();
        telemetry.addLine("功率  方向  速度 m/s  電壓 V   p12");
        for (int i = 0; i < kPowers.length; i++) {
            if (sampleValid[i]) {
                telemetry.addLine(String.format("%.2f  %s  %.3f  %.2f  %.3f",
                        kPowers[i], sampleForward[i] ? "前" : "後",
                        sampleSpeedMps[i], sampleVolts[i], samplePower12[i]));
            } else {
                telemetry.addLine(String.format("%.2f  --", kPowers[i]));
            }
        }

        // 9-4 回歸結果
        telemetry.addLine();
        if (fit == null) {
            telemetry.addLine("回歸：至少要 2 筆不同速度的樣本");
        } else {
            double ksPower = fit[0];
            double kvPowerPerMps = fit[1];
            double rSquared = fit[2];
            double achievableMps = kvPowerPerMps > 0 ? (1.0 - ksPower) / kvPowerPerMps : Double.NaN;

            telemetry.addLine(String.format("kS = %.4f   kV = %.4f   R² = %.4f", ksPower, kvPowerPerMps, rSquared));
            telemetry.addLine(String.format("12 V 可達速度 (1 − kS) / kV = %.3f m/s", achievableMps));
            if (rSquared < kMinRSquared) {
                telemetry.addLine(String.format("! R² < %.2f：數據不夠線性，重跑可疑的點（X）", kMinRSquared));
            }
            if (ksPower < 0) {
                telemetry.addLine("! kS < 0：不合理，檢查低功率的點是否打滑或沒穩定");
            }
            if (!(kvPowerPerMps > 0)) {
                telemetry.addLine("! kV ≤ 0：不合理，檢查速度方向與 Pinpoint 設定");
            }

            // 9-5 要填的值
            telemetry.addLine();
            telemetry.addLine("== 填進 Swerve/Constants DriveConstants 2-7-2 ==");
            telemetry.addLine(String.format("kDriveKsPower = %.4f;", ksPower));
            telemetry.addLine(String.format("kDriveKvPowerPerMps = %.4f;", kvPowerPerMps));
        }
        telemetry.addLine(String.format("（目前 Constants：kS = %.4f  kV = %.4f）",
                DriveConstants.kDriveKsPower, DriveConstants.kDriveKvPowerPerMps));
        telemetry.update();
    }

    private String phaseText() {
        switch (phase) {
            case ALIGN:   return "對齊";
            case ACCEL:   return "加速";
            case MEASURE: return "量測";
            case IDLE:
            default:      return "閒置";
        }
    }

    // =====================================================================
    // 10. 工具方法
    // =====================================================================

    /** 四輪朝 0°、給同一個原始功率（不經過前饋、不乘 cos、沒有電壓補償） */
    private void setAllPower(double power) {
        for (SwerveModule m : modules) m.setDesiredPower(0.0, power, false);
    }

    /** 四輪停止（驅動與轉向都 0） */
    private void stopAll() {
        for (SwerveModule m : modules) m.stop();
    }

    private void resetAccumulators() {
        chunkSec = 0.0;
        chunkSpeedSumMps = 0.0;
        chunkCount = 0;
        prevChunkAvgMps = Double.NaN;
        measureSpeedSumMps = 0.0;
        measureVoltsSum = 0.0;
        measureCount = 0;
    }

    private boolean anyEncoderFault() {
        for (SwerveModule m : modules) {
            if (m.getEncoderHealth() == SwerveModule.EncoderHealth.FAULT) return true;
        }
        return false;
    }

    private String faultNames() {
        StringBuilder sb = new StringBuilder();
        for (SwerveModule m : modules) {
            if (m.getEncoderHealth() == SwerveModule.EncoderHealth.FAULT) sb.append(m.getName()).append(' ');
        }
        return sb.toString().trim();
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    /** 按下瞬間才回傳 true */
    private boolean pressed(int id, boolean now) {
        boolean result = now && !lastButtons[id];
        lastButtons[id] = now;
        return result;
    }

    // =====================================================================
    // 11. 內部類別
    // =====================================================================

    /** 單段量測的狀態 */
    private enum Phase {
        IDLE,      // 閒置：一律停車
        ALIGN,     // 對齊：輪子轉 0°、功率 0
        ACCEL,     // 加速：給功率，等速度穩定
        MEASURE    // 量測：累加速度與電壓
    }
}
