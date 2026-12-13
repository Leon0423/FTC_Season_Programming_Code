package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.HeadingHoldGains;
import org.firstinspires.ftc.teamcode.Swerve.SwerveJoystickCmd;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.config.PidfGains;
import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Swerve 轉向 PIDF 即時調參（電腦透過 HTTP 控制）
 *
 *   用法：
 *     1. Driver Station 選這個 OpMode → INIT → START（只會轉向，驅動馬達不出力）
 *     2. 電腦連上 Control Hub Wi-Fi，用 tools/pidf_tuner 的腳本或儀表板操作
 *        網址 http://192.168.43.1:8099
 *
 *   HTTP API（角度一律 deg，增益單位見 PidfGains）：
 *     GET  /api/state                   目前模式、四顆 pod 的目標 / 角度 / 功率 / PIDF
 *     POST /api/gains                   {"FL":{"kP":..,"kI":..,"kD":..,"kF":..}, "ALL":{...}}
 *     POST /api/trial                   {"stepsDeg":[90,0,-45,0], "holdSec":1.0,
 *                                        "settleSec":1.0, "startDeg":0}  → {"trialId":n}
 *     GET  /api/trial/result?id=n       測試完成後的完整取樣資料
 *     POST /api/hold                    {"targetDeg":x}  四顆 pod 持續追這個角度
 *     POST /api/stop                    停止（中斷測試）
 *
 *   Heading hold 測試（TeleOp 放開旋轉搖桿後鎖車頭的 P 控制，跑的是 SwerveJoystickCmd 本身）：
 *     GET  /api/heading/gains           目前 heading hold 調參值
 *     POST /api/heading/gains           {"kP":3, "maxOmegaDegPerSec":180, "toleranceDeg":1.5, "delaySec":0.15}（沒給的不改）
 *     POST /api/heading/trial           {"settleSec":0.8, "events":[
 *                                          {"type":"step", "deltaDeg":30, "holdSec":1.5},
 *                                          {"type":"release", "stick":0.6, "turnSec":0.6, "holdSec":1.8}]}
 *                                        → {"trialId":n}，結果一樣用 GET /api/trial/result?id=n 取
 *       step    ：鎖住目標直接改 deltaDeg（等同車子被撞歪），看 P 拉回來的過程
 *       release ：假旋轉搖桿推 stick（-1 ~ 1，逆時針為正）turnSec 秒後放開，看放開後鎖方向的過程
 *
 *   開迴路測試（分階段調參用，轉向伺服直接給功率、不跑 PID），結果一樣用 GET /api/trial/result?id=n 取：
 *     POST /api/podtest {"type":"ramp", "ratePerSec":0.08, "maxPower":0.35, "moveDeg":1.5}
 *       功率從 0 慢慢加大，pod 轉超過 moveDeg 就記下當下功率並停（正、反各一次）→ 結果的 breakaway
 *     POST /api/podtest {"type":"relay", "amplitude":0.12, "hysteresisDeg":1.5, "durationSec":3,
 *                        "settleSec":1, "centerDeg":0, "biasPower":{"FL":0.06, ...}}
 *       先用 PIDF 回到 centerDeg settleSec 秒，再用 ±(biasPower + amplitude) 的繼電器讓 pod 小幅振盪
 *
 * ! 四顆 pod 的轉向會真的轉動，測試前確認輪子附近沒有手和線。
 * ! Heading hold 測試會讓驅動馬達出力、整台車原地轉：車子要放在地上，周圍淨空。
 * ! 調好的值不會自動寫回 Constants：PIDF 抄到 DriveConstants 2-7，heading hold 抄到 OIConstants 5-4。
 *
 * 檔案分區：
 *   1. 常數
 *   2. 欄位：硬體
 *   3. 欄位：控制狀態（只有主迴圈改）
 *   4. 欄位：跨執行緒（HTTP ↔ 主迴圈）
 *   5. 主流程 runOpMode
 *   6. 控制輸出
 *   7. HTTP 請求處理（HTTP 執行緒）
 *   8. 狀態 JSON / Telemetry
 *   9. 工具方法
 *  10. 內部類別：Trial、HeadingTrial、HeadingEvent、PodTest、Mode
 *
 *   Heading hold 測試的程式放在：6-4 ~ 6-6（主迴圈）、7-5 ~ 7-6（HTTP）
 *   開迴路測試的程式放在：6-7 ~ 6-8（主迴圈）、7-7（HTTP）
 */
@TeleOp(name = "Swerve_PIDF_LiveTuner", group = "Swerve")
public class PidfLiveTuner extends LinearOpMode {

    // =====================================================================
    // 1. 常數
    // =====================================================================

    public static final int kHttpPort = 8099;                  // Control Hub 自己的網頁用 8080，避開
    private static final double kStateIntervalSec = 0.04;      // 單位 s：狀態 JSON 更新週期
    private static final double kTelemetryIntervalSec = 0.25;  // 單位 s：Driver Station 更新週期
    private static final double kMaxTargetDeg = 180.0;         // 單位 deg：目標角度範圍 ±180（誤差會包到 ±180）
    private static final double kMaxTrialSec = 60.0;           // 單位 s：單次測試最長時間
    private static final double kMaxGainPID = 20.0;            // P / I / D 上限（防呆）
    private static final double kMaxGainF = 1.0;               // F 上限 (power)

    // 1-1 Heading hold 測試防呆
    private static final double kMaxHeadingStepDeg = 120.0;    // 單位 deg：單一步階最大角度
    private static final double kMaxHeadingRunawayDeg = 720.0; // 單位 deg：相對起點轉超過這個角度就中止（失控保護）
    private static final int kMaxHeadingEvents = 30;
    private static final double[] kRangeHeadingKP = {0.0, 20.0};            // 單位 (rad/s) / rad
    private static final double[] kRangeHeadingMaxOmegaDeg = {10.0, 720.0}; // 單位 deg/s
    private static final double[] kRangeHeadingToleranceDeg = {0.0, 10.0};  // 單位 deg
    private static final double[] kRangeHeadingDelaySec = {0.0, 1.0};       // 單位 s

    // 1-2 開迴路測試防呆（斜坡 / 繼電器）
    // ! 這兩種測試不跑 PID，功率上限就是保護：不要為了量到東西把上限放太大
    private static final double[] kRangeRampRatePerSec = {0.01, 0.5};   // 單位 power/s
    private static final double[] kRangeRampMaxPower = {0.05, 0.8};     // 單位 power
    private static final double[] kRangeRampMoveDeg = {0.5, 20.0};      // 單位 deg
    private static final double kRampGapSec = 0.5;                      // 單位 s：正轉與反轉之間停多久
    private static final double[] kRangeRelayAmplitude = {0.02, 0.5};   // 單位 power
    private static final double[] kRangeRelayBias = {0.0, 0.8};         // 單位 power（= A 量到的起動功率，實機約 0.5）
    private static final double[] kRangeRelayHysteresisDeg = {0.0, 10.0};  // 單位 deg
    private static final double[] kRangeRelayDurationSec = {1.0, 10.0};    // 單位 s
    private static final double[] kRangeRelaySettleSec = {0.0, 5.0};       // 單位 s

    // =====================================================================
    // 2. 欄位：硬體
    // =====================================================================

    private final SwerveModule[] modules = new SwerveModule[4];   // 順序 FL, FR, BL, BR
    // * 模組由 SwerveSubsystem 建立：PIDF 測試和 heading hold 測試用同一組模組，調好的 PIDF 直接沿用
    private SwerveSubsystem swerve;
    private SwerveJoystickCmd joystickCmd;
    private final String[] podNames = new String[4];
    private List<LynxModule> hubs;
    private VoltageSensor voltageSensor;

    // =====================================================================
    // 3. 欄位：控制狀態（只有主迴圈改）
    // =====================================================================

    private Mode mode = Mode.IDLE;
    private double targetRad = 0.0;          // 單位 rad：目前四顆 pod 的共同目標
    private Trial activeTrial = null;
    private double loopHz = 0.0;             // 迴圈頻率（指數平滑）
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();

    // 3-1 Heading hold 測試
    private final HeadingHoldGains holdGains = HeadingHoldGains.defaults();  // 只在主迴圈改
    private HeadingTrial activeHeadingTrial = null;
    private double fakeTurnStick = 0.0;      // 假旋轉搖桿 (-1 ~ 1，逆時針為正)，SwerveJoystickCmd 讀它

    // 3-2 開迴路測試
    private PodTest activePodTest = null;

    // =====================================================================
    // 4. 欄位：跨執行緒（HTTP ↔ 主迴圈）
    // =====================================================================

    private final ConcurrentLinkedQueue<Runnable> commands = new ConcurrentLinkedQueue<>();
    private final AtomicInteger trialIdGenerator = new AtomicInteger(0);
    private volatile boolean started = false;          // 已按 START 才允許出力
    private volatile Mode publicMode = Mode.IDLE;      // 給 HTTP 執行緒看的模式
    private volatile String stateJson = "{\"ok\":true,\"mode\":\"BOOT\"}";
    private volatile int lastTrialId = 0;              // 最後完成的測試編號
    private volatile String lastTrialJson = null;      // 最後完成的測試資料
    private volatile int abortedTrialId = 0;           // 被中斷的測試編號
    private volatile int runningTrialId = 0;
    private volatile double runningTrialProgress = 0.0;
    private volatile String serverError = null;
    private volatile boolean gyroAvailable = false;     // 沒有陀螺儀就不能測 heading hold
    private volatile String holdGainsJson = "{}";       // 給 GET /api/heading/gains

    // =====================================================================
    // 5. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        // 5-1 建立底盤，四顆模組從底盤取（PIDF 初始值 = Constants）
        // ! SwerveSubsystem 建構子會用掉 PoseStorage 的 Auto 結束位置（調參 OpMode 不需要）
        swerve = new SwerveSubsystem(hardwareMap);
        for (int i = 0; i < 4; i++) {
            modules[i] = swerve.getModule(i);
            podNames[i] = modules[i].getName();
        }
        gyroAvailable = swerve.getGyroType() != SwerveSubsystem.GyroType.NONE;

        // 5-1-1 Heading hold 測試跟 TeleOp 走同一條路：SwerveJoystickCmd + TeleOp 的電壓補償設定
        // * 平移固定 0、robot-centric，只有旋轉搖桿由測試控制
        swerve.setVoltageCompensation(DriveConstants.kTeleOpVoltageCompensation);
        joystickCmd = new SwerveJoystickCmd(swerve,
                () -> 0.0, () -> 0.0, () -> fakeTurnStick, () -> false, holdGains);
        holdGainsJson = holdGains.toJson();

        // 5-2 Bulk read 改手動：每個 loop 清一次快取，同一個 loop 內重複讀不會再觸發讀取
        // ! 要放在 SwerveSubsystem 建構之後：它的建構子會把 bulk read 設成 AUTO
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        voltageSensor = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;

        // 5-3 啟動 HTTP 伺服器
        TunerHttpServer server = new TunerHttpServer(kHttpPort, this::handleRequest);
        try {
            server.start();
        } catch (Exception e) {
            serverError = e.toString();
        }

        try {
            // 5-4 INIT：只接受改 PIDF，不出力
            while (opModeInInit()) {
                clearBulkCache();
                runCommands();
                stopAll();
                updateLoopHz();
                publishState(false);
                showTelemetry(false);
            }

            // 5-5 START 之後才允許轉向
            started = true;
            while (opModeIsActive()) {
                clearBulkCache();
                runCommands();
                runControl();
                updateLoopHz();
                publishState(false);
                showTelemetry(false);
            }
        } finally {
            // 5-6 結束：停止輸出、關伺服器
            started = false;
            stopAll();
            server.stop();
        }
    }

    // =====================================================================
    // 6. 控制輸出
    // =====================================================================

    /** 依目前模式輸出 */
    private void runControl() {
        switch (mode) {
            case HOLD:
                for (SwerveModule m : modules) m.runTurnOnly(targetRad);
                break;

            case TRIAL:
                runTrialStep();
                break;

            case HEADING_TRIAL:
                runHeadingTrialStep();
                break;

            case PODTEST:
                runPodTestStep();
                break;

            default:
                stopAll();
                break;
        }
    }

    /** 測試進行中：依時間切換目標，並記錄取樣 */
    private void runTrialStep() {
        Trial trial = activeTrial;
        double t = trial.timer.seconds();

        // 6-1 時間到 → 結束、整理資料
        if (t >= trial.totalSec()) {
            finishTrial(trial);
            return;
        }

        // 6-2 輸出
        targetRad = trial.targetRadAt(t);
        for (SwerveModule m : modules) m.runTurnOnly(targetRad);

        // 6-3 記錄：t, target, 角度 ×4, 功率 ×4（同一個 loop 讀的是同一份 bulk 快取）
        float[] row = new float[10];
        row[0] = (float) t;
        row[1] = (float) Math.toDegrees(targetRad);
        for (int i = 0; i < 4; i++) {
            row[2 + i] = (float) Math.toDegrees(modules[i].getTurningPosition());
            row[6 + i] = (float) modules[i].getLastTurnPower();
        }
        trial.rows.add(row);
        runningTrialProgress = t / trial.totalSec();
    }

    private void startTrial(Trial trial) {
        for (int i = 0; i < 4; i++) trial.gains[i] = modules[i].getTurnPidf();
        trial.voltageStart = readVoltage();
        trial.timer.reset();
        activeTrial = trial;
        runningTrialId = trial.id;
        runningTrialProgress = 0.0;
        setMode(Mode.TRIAL);
    }

    private void finishTrial(Trial trial) {
        stopAll();
        trial.voltageEnd = readVoltage();
        lastTrialJson = trial.toJson(podNames);   // 先寫資料，再更新編號，避免讀到舊資料
        lastTrialId = trial.id;
        activeTrial = null;
        runningTrialId = 0;
        setMode(Mode.IDLE);
    }

    private void abortTrial() {
        if (activeTrial != null) {
            abortedTrialId = activeTrial.id;
            activeTrial = null;
            runningTrialId = 0;
        }
        if (activeHeadingTrial != null) {
            abortedTrialId = activeHeadingTrial.id;
            activeHeadingTrial = null;
            runningTrialId = 0;
            fakeTurnStick = 0.0;
        }
        if (activePodTest != null) {
            abortedTrialId = activePodTest.id;
            activePodTest = null;
            runningTrialId = 0;
        }
    }

    // ---------------------------------------------------------------------
    // 6-4 Heading hold 測試：開始
    // ---------------------------------------------------------------------

    private void startHeadingTrial(HeadingTrial trial) {
        // 6-4-1 這一圈的編碼器 / 陀螺儀還沒經過 swerve.periodic()，先讀一次
        swerve.periodic();

        // 6-4-2 重設搖桿駕駛（限制器歸零），heading hold 打開並鎖在目前方向
        fakeTurnStick = 0.0;
        joystickCmd.initialize();
        joystickCmd.setHeadingHoldEnabled(true);
        joystickCmd.holdHeadingAt(swerve.getHeading());

        trial.gains = holdGains.copy();
        trial.voltageStart = readVoltage();
        trial.lastHeadingRad = swerve.getHeading();
        trial.timer.reset();
        activeHeadingTrial = trial;
        runningTrialId = trial.id;
        runningTrialProgress = 0.0;
        setMode(Mode.HEADING_TRIAL);
    }

    // ---------------------------------------------------------------------
    // 6-5 Heading hold 測試：每一圈
    // ---------------------------------------------------------------------

    private void runHeadingTrialStep() {
        HeadingTrial trial = activeHeadingTrial;
        double t = trial.timer.seconds();

        // 6-5-1 朝向展開成「相對起點、不包角」的連續值，轉超過 180° 也不會跳
        double headingRad = swerve.getHeading();
        trial.unwrappedRad += SwerveModule.angleWrap(headingRad - trial.lastHeadingRad);
        trial.lastHeadingRad = headingRad;

        // 6-5-2 結束 / 安全檢查
        if (t >= trial.totalSec()) {
            finishHeadingTrial(trial, null);
            return;
        }
        // ! 編碼器故障時 setModuleStates() 已經四顆全停，測試資料也沒意義，直接結束
        if (!swerve.allEncodersHealthy()) {
            finishHeadingTrial(trial, "encoder fault");
            return;
        }
        // ! 轉太多圈代表方向寫反或 P 太大失控，立刻停
        if (Math.abs(Math.toDegrees(trial.unwrappedRad)) > kMaxHeadingRunawayDeg) {
            finishHeadingTrial(trial, "runaway");
            return;
        }

        // 6-5-3 換到下一個事件：step 事件把鎖住的目標直接加 delta
        int index = trial.eventIndexAt(t);
        if (index != trial.currentEvent) {
            trial.currentEvent = index;
            HeadingEvent ev = trial.events[index];
            if (ev.isStep) {
                joystickCmd.holdHeadingAt(joystickCmd.getHeadingHoldTargetRad() + ev.deltaRad);
            }
        }

        // 6-5-4 假搖桿：release 事件前 turnSec 秒推 stick，之後放開
        double stick = 0.0;
        if (index >= 0) {
            HeadingEvent ev = trial.events[index];
            if (!ev.isStep && t - ev.startSec < ev.turnSec) stick = ev.stick;
        }
        fakeTurnStick = stick;

        // 6-5-5 跟 TeleOp 同一份程式輸出（限制器 → heading hold → drive）
        joystickCmd.execute();

        // 6-5-6 記錄：t, 事件, 車頭, 目標, 是否鎖定, 旋轉輸出, 搖桿（角度都是相對起點的 deg）
        double targetRelRad = trial.unwrappedRad
                + SwerveModule.angleWrap(joystickCmd.getHeadingHoldTargetRad() - headingRad);
        trial.rows.add(new float[]{
                (float) t,
                index,
                (float) Math.toDegrees(trial.unwrappedRad),
                (float) Math.toDegrees(targetRelRad),
                joystickCmd.isHoldingHeading() ? 1f : 0f,
                (float) Math.toDegrees(joystickCmd.getLastTurnOutputRadPerSec()),
                (float) stick});
        runningTrialProgress = t / trial.totalSec();
    }

    // ---------------------------------------------------------------------
    // 6-6 Heading hold 測試：結束（fault = null 代表正常結束）
    // ---------------------------------------------------------------------

    private void finishHeadingTrial(HeadingTrial trial, String fault) {
        fakeTurnStick = 0.0;
        swerve.stopModules();
        trial.fault = fault;
        trial.voltageEnd = readVoltage();
        lastTrialJson = trial.toJson();   // 先寫資料，再更新編號，避免讀到舊資料
        lastTrialId = trial.id;
        activeHeadingTrial = null;
        runningTrialId = 0;
        setMode(Mode.IDLE);
    }

    // ---------------------------------------------------------------------
    // 6-7 開迴路測試：開始 / 結束
    // ---------------------------------------------------------------------

    private void startPodTest(PodTest test) {
        for (int i = 0; i < 4; i++) test.prevAngleRad[i] = modules[i].getTurningPosition();
        if (!test.isRamp) targetRad = test.centerRad;
        test.voltageStart = readVoltage();
        test.timer.reset();
        activePodTest = test;
        runningTrialId = test.id;
        runningTrialProgress = 0.0;
        setMode(Mode.PODTEST);
    }

    private void finishPodTest(PodTest test, String fault) {
        stopAll();
        test.fault = fault;
        test.voltageEnd = readVoltage();
        lastTrialJson = test.toJson(podNames);   // 先寫資料，再更新編號，避免讀到舊資料
        lastTrialId = test.id;
        activePodTest = null;
        runningTrialId = 0;
        setMode(Mode.IDLE);
    }

    // ---------------------------------------------------------------------
    // 6-8 開迴路測試：每一圈
    // ---------------------------------------------------------------------

    private void runPodTestStep() {
        PodTest test = activePodTest;
        double t = test.timer.seconds();

        // 6-8-1 累計每顆 pod 轉了多少（展開，不怕跨 ±180°）
        for (int i = 0; i < 4; i++) {
            double angleRad = modules[i].getTurningPosition();
            test.travelRad[i] += SwerveModule.angleWrap(angleRad - test.prevAngleRad[i]);
            test.prevAngleRad[i] = angleRad;
        }

        // 6-8-2 結束 / 安全檢查
        if (t >= test.totalSec()) {
            finishPodTest(test, null);
            return;
        }
        for (SwerveModule m : modules) {
            if (!m.isEncoderHealthy()) {
                finishPodTest(test, "encoder fault");
                return;
            }
        }

        // 6-8-3 輸出
        for (int i = 0; i < 4; i++) {
            double power;
            if (test.isRamp) {
                power = rampPower(test, i, t);
            } else if (t < test.settleSec) {
                // * 繼電器開始前先用 PIDF 回到中心角度
                modules[i].runTurnOnly(test.centerRad);
                test.lastPower[i] = modules[i].getLastTurnPower();
                continue;
            } else {
                double errRad = SwerveModule.angleWrap(test.centerRad - modules[i].getTurningPosition());
                if (errRad > test.hysteresisRad) test.relaySign[i] = 1.0;
                else if (errRad < -test.hysteresisRad) test.relaySign[i] = -1.0;
                power = test.relaySign[i] * Math.min(1.0, test.biasPower[i] + test.amplitude);
            }
            modules[i].runTurnOpenLoop(power);
            test.lastPower[i] = power;
        }

        // 6-8-4 記錄：t, target, 角度 ×4, 功率 ×4（跟階躍測試同格式）
        float[] row = new float[10];
        row[0] = (float) t;
        row[1] = (float) Math.toDegrees(test.isRamp ? 0.0 : test.centerRad);
        for (int i = 0; i < 4; i++) {
            row[2 + i] = (float) Math.toDegrees(modules[i].getTurningPosition());
            row[6 + i] = (float) test.lastPower[i];
        }
        test.rows.add(row);
        runningTrialProgress = t / test.totalSec();
    }

    /** 斜坡的功率：正轉段 → 停 → 反轉段；pod 轉超過 moveRad 就記下上一圈的功率，這一段之後不再出力 */
    private double rampPower(PodTest test, int i, double t) {
        // 6-8-5 停頓段：清掉累計轉角，反轉段從 0 開始算
        if (t >= test.rampSec && t < test.rampSec + kRampGapSec) {
            test.travelRad[i] = 0.0;
            return 0.0;
        }
        boolean positive = t < test.rampSec;
        double[] breakaway = positive ? test.breakPos : test.breakNeg;
        if (Double.isNaN(breakaway[i]) && Math.abs(test.travelRad[i]) > test.moveRad) {
            breakaway[i] = Math.abs(test.lastPower[i]);
        }
        if (!Double.isNaN(breakaway[i])) return 0.0;
        double tt = positive ? t : t - test.rampSec - kRampGapSec;
        double power = Math.min(test.maxPower, test.ratePerSec * tt);
        return positive ? power : -power;
    }

    private void stopAll() {
        for (SwerveModule m : modules) {
            if (m != null) m.stop();
        }
    }

    private void setMode(Mode newMode) {
        mode = newMode;
        publicMode = newMode;
    }

    /** 執行 HTTP 執行緒丟過來的命令（硬體只在主迴圈操作） */
    private void runCommands() {
        Runnable command;
        while ((command = commands.poll()) != null) {
            command.run();
        }
    }

    // =====================================================================
    // 7. HTTP 請求處理（在 HTTP 執行緒執行，不可碰硬體）
    // =====================================================================

    private TunerHttpServer.Response handleRequest(String method, String path,
                                                   Map<String, String> query, String body)
            throws Exception {
        switch (path) {
            case "/":
            case "/api/state":
                return TunerHttpServer.Response.ok(stateJson);

            case "/api/gains":
                return handleGains(method, body);

            case "/api/trial":
                return handleTrial(method, body);

            case "/api/trial/result":
                return handleTrialResult(query);

            case "/api/hold":
                return handleHold(method, body);

            case "/api/heading/gains":
                return handleHeadingGains(method, body);

            case "/api/heading/trial":
                return handleHeadingTrial(method, body);

            case "/api/podtest":
                return handlePodTest(method, body);

            case "/api/stop":
                if (!method.equals("POST")) return TunerHttpServer.Response.error(400, "use POST");
                commands.add(() -> {
                    abortTrial();
                    setMode(Mode.IDLE);
                });
                return TunerHttpServer.Response.ok("{\"ok\":true}");

            default:
                return TunerHttpServer.Response.error(404, "unknown path " + path);
        }
    }

    /** 7-1 改 PIDF：沒給的欄位維持原值；"ALL" 套用到四顆 */
    private TunerHttpServer.Response handleGains(String method, String body) throws Exception {
        if (!method.equals("POST")) return TunerHttpServer.Response.error(400, "use POST");
        if (isTrialRunning()) {
            return TunerHttpServer.Response.error(409, "trial running, wait until it finishes");
        }

        JSONObject json = new JSONObject(body);
        final Double[][] updates = new Double[4][];   // [pod][P, I, D, F]，null = 不改
        for (int i = 0; i < 4; i++) {
            JSONObject podJson = json.optJSONObject(podNames[i]);
            if (podJson == null) podJson = json.optJSONObject("ALL");
            if (podJson == null) continue;
            updates[i] = new Double[]{
                    readGain(podJson, "kP", kMaxGainPID),
                    readGain(podJson, "kI", kMaxGainPID),
                    readGain(podJson, "kD", kMaxGainPID),
                    readGain(podJson, "kF", kMaxGainF)};
        }

        commands.add(() -> {
            for (int i = 0; i < 4; i++) {
                if (updates[i] == null) continue;
                PidfGains old = modules[i].getTurnPidf();
                modules[i].setTurnPidf(new PidfGains(
                        orDefault(updates[i][0], old.kP),
                        orDefault(updates[i][1], old.kI),
                        orDefault(updates[i][2], old.kD),
                        orDefault(updates[i][3], old.kF)));
            }
        });
        return TunerHttpServer.Response.ok("{\"ok\":true}");
    }

    /** 7-2 開始階躍測試 */
    private TunerHttpServer.Response handleTrial(String method, String body) throws Exception {
        if (!method.equals("POST")) return TunerHttpServer.Response.error(400, "use POST");
        if (!started) return TunerHttpServer.Response.error(409, "press START on Driver Station first");
        if (isTrialRunning()) return TunerHttpServer.Response.error(409, "trial already running");

        JSONObject json = new JSONObject(body.isEmpty() ? "{}" : body);
        JSONArray stepsJson = json.optJSONArray("stepsDeg");
        if (stepsJson == null || stepsJson.length() == 0) {
            return TunerHttpServer.Response.error(400, "stepsDeg is required");
        }

        // 7-2-1 讀取並檢查參數（角度 deg → rad 只在這裡換算一次）
        double[] stepsRad = new double[stepsJson.length()];
        for (int i = 0; i < stepsRad.length; i++) {
            double deg = stepsJson.getDouble(i);
            if (Math.abs(deg) > kMaxTargetDeg) {
                return TunerHttpServer.Response.error(400, "step out of range ±" + kMaxTargetDeg + "°");
            }
            stepsRad[i] = Math.toRadians(deg);
        }
        double holdSec = json.optDouble("holdSec", 1.0);
        double settleSec = json.optDouble("settleSec", 1.0);
        double startDeg = json.optDouble("startDeg", 0.0);
        if (holdSec < 0.2 || holdSec > 5.0) return TunerHttpServer.Response.error(400, "holdSec 0.2 ~ 5");
        if (settleSec < 0.0 || settleSec > 5.0) return TunerHttpServer.Response.error(400, "settleSec 0 ~ 5");
        if (Math.abs(startDeg) > kMaxTargetDeg) return TunerHttpServer.Response.error(400, "startDeg out of range");

        final Trial trial = new Trial(trialIdGenerator.incrementAndGet(),
                Math.toRadians(startDeg), stepsRad, holdSec, settleSec);
        if (trial.totalSec() > kMaxTrialSec) {
            return TunerHttpServer.Response.error(400, "trial longer than " + kMaxTrialSec + " s");
        }

        commands.add(() -> startTrial(trial));
        return TunerHttpServer.Response.ok(String.format(Locale.US,
                "{\"ok\":true,\"trialId\":%d,\"totalSec\":%.3f}", trial.id, trial.totalSec()));
    }

    /** 7-3 取得測試結果 */
    private TunerHttpServer.Response handleTrialResult(Map<String, String> query) {
        int id;
        try {
            id = Integer.parseInt(query.get("id"));
        } catch (Exception e) {
            return TunerHttpServer.Response.error(400, "id is required");
        }

        if (id == lastTrialId && lastTrialJson != null) {
            return TunerHttpServer.Response.ok(lastTrialJson);
        }
        if (id == abortedTrialId) return TunerHttpServer.Response.error(409, "trial aborted");
        if (id == runningTrialId || id > lastTrialId) {
            return TunerHttpServer.Response.ok(String.format(Locale.US,
                    "{\"ok\":true,\"id\":%d,\"done\":false,\"progress\":%.3f}", id, runningTrialProgress));
        }
        return TunerHttpServer.Response.error(404, "only the latest trial is kept");
    }

    /** 7-4 持續追一個角度 */
    private TunerHttpServer.Response handleHold(String method, String body) throws Exception {
        if (!method.equals("POST")) return TunerHttpServer.Response.error(400, "use POST");
        if (!started) return TunerHttpServer.Response.error(409, "press START on Driver Station first");

        double deg = new JSONObject(body).getDouble("targetDeg");
        if (Math.abs(deg) > kMaxTargetDeg) return TunerHttpServer.Response.error(400, "targetDeg out of range");
        final double rad = Math.toRadians(deg);

        commands.add(() -> {
            abortTrial();
            targetRad = rad;
            setMode(Mode.HOLD);
        });
        return TunerHttpServer.Response.ok("{\"ok\":true}");
    }

    /** 7-5 Heading hold 調參值：GET 讀、POST 改（沒給的欄位不改；角度 deg → rad 只在這裡換算一次） */
    private TunerHttpServer.Response handleHeadingGains(String method, String body) throws Exception {
        if (method.equals("GET")) return TunerHttpServer.Response.ok("{\"ok\":true,\"gains\":" + holdGainsJson + "}");
        if (!method.equals("POST")) return TunerHttpServer.Response.error(400, "use GET or POST");
        if (isTrialRunning()) return TunerHttpServer.Response.error(409, "trial running, wait until it finishes");

        JSONObject json = new JSONObject(body.isEmpty() ? "{}" : body);
        final Double kP = readRanged(json, "kP", kRangeHeadingKP);
        final Double maxOmegaDeg = readRanged(json, "maxOmegaDegPerSec", kRangeHeadingMaxOmegaDeg);
        final Double toleranceDeg = readRanged(json, "toleranceDeg", kRangeHeadingToleranceDeg);
        final Double delaySec = readRanged(json, "delaySec", kRangeHeadingDelaySec);

        commands.add(() -> {
            if (kP != null) holdGains.kP = kP;
            if (maxOmegaDeg != null) holdGains.maxOmegaRadPerSec = Math.toRadians(maxOmegaDeg);
            if (toleranceDeg != null) holdGains.toleranceRad = Math.toRadians(toleranceDeg);
            if (delaySec != null) holdGains.delaySec = delaySec;
            holdGainsJson = holdGains.toJson();
        });
        return TunerHttpServer.Response.ok("{\"ok\":true}");
    }

    /** 7-6 開始 heading hold 測試 */
    private TunerHttpServer.Response handleHeadingTrial(String method, String body) throws Exception {
        if (!method.equals("POST")) return TunerHttpServer.Response.error(400, "use POST");
        if (!started) return TunerHttpServer.Response.error(409, "press START on Driver Station first");
        if (!gyroAvailable) return TunerHttpServer.Response.error(409, "no gyro (Pinpoint / IMU) found");
        if (isTrialRunning()) return TunerHttpServer.Response.error(409, "trial already running");

        JSONObject json = new JSONObject(body.isEmpty() ? "{}" : body);
        double settleSec = json.optDouble("settleSec", 0.8);
        if (settleSec < 0.0 || settleSec > 5.0) return TunerHttpServer.Response.error(400, "settleSec 0 ~ 5");
        JSONArray eventsJson = json.optJSONArray("events");
        if (eventsJson == null || eventsJson.length() == 0 || eventsJson.length() > kMaxHeadingEvents) {
            return TunerHttpServer.Response.error(400, "events: 1 ~ " + kMaxHeadingEvents + " items");
        }

        // 7-6-1 讀取並檢查每個事件（deg → rad 只在這裡換算一次）
        HeadingEvent[] events = new HeadingEvent[eventsJson.length()];
        double startSec = settleSec;
        for (int i = 0; i < events.length; i++) {
            JSONObject e = eventsJson.getJSONObject(i);
            String type = e.optString("type", "");
            double holdSec = e.optDouble("holdSec", 1.5);
            if (holdSec < 0.3 || holdSec > 5.0) return TunerHttpServer.Response.error(400, "holdSec 0.3 ~ 5");
            if (type.equals("step")) {
                double deltaDeg = e.optDouble("deltaDeg", Double.NaN);
                if (Double.isNaN(deltaDeg) || Math.abs(deltaDeg) < 1.0 || Math.abs(deltaDeg) > kMaxHeadingStepDeg) {
                    return TunerHttpServer.Response.error(400, "deltaDeg 1 ~ " + kMaxHeadingStepDeg + " (±)");
                }
                events[i] = HeadingEvent.step(Math.toRadians(deltaDeg), holdSec, startSec);
            } else if (type.equals("release")) {
                double stick = e.optDouble("stick", Double.NaN);
                double turnSec = e.optDouble("turnSec", 0.6);
                if (Double.isNaN(stick) || Math.abs(stick) < 0.1 || Math.abs(stick) > 1.0) {
                    return TunerHttpServer.Response.error(400, "stick 0.1 ~ 1 (±)");
                }
                if (turnSec < 0.1 || turnSec > 3.0) return TunerHttpServer.Response.error(400, "turnSec 0.1 ~ 3");
                events[i] = HeadingEvent.release(stick, turnSec, holdSec, startSec);
            } else {
                return TunerHttpServer.Response.error(400, "event type must be step or release");
            }
            startSec += events[i].durationSec();
        }

        final HeadingTrial trial = new HeadingTrial(trialIdGenerator.incrementAndGet(), settleSec, events);
        if (trial.totalSec() > kMaxTrialSec) {
            return TunerHttpServer.Response.error(400, "trial longer than " + kMaxTrialSec + " s");
        }
        commands.add(() -> startHeadingTrial(trial));
        return TunerHttpServer.Response.ok(String.format(Locale.US,
                "{\"ok\":true,\"trialId\":%d,\"totalSec\":%.3f}", trial.id, trial.totalSec()));
    }

    /** 7-7 開始開迴路測試（斜坡 / 繼電器；deg → rad 只在這裡換算一次） */
    private TunerHttpServer.Response handlePodTest(String method, String body) throws Exception {
        if (!method.equals("POST")) return TunerHttpServer.Response.error(400, "use POST");
        if (!started) return TunerHttpServer.Response.error(409, "press START on Driver Station first");
        if (isTrialRunning()) return TunerHttpServer.Response.error(409, "trial already running");

        JSONObject json = new JSONObject(body.isEmpty() ? "{}" : body);
        String type = json.optString("type", "");
        int id = trialIdGenerator.incrementAndGet();
        final PodTest test;
        try {
            if (type.equals("ramp")) {
                test = PodTest.ramp(id, json.toString(),
                        orDefault(readRanged(json, "ratePerSec", kRangeRampRatePerSec), 0.08),
                        orDefault(readRanged(json, "maxPower", kRangeRampMaxPower), 0.35),
                        Math.toRadians(orDefault(readRanged(json, "moveDeg", kRangeRampMoveDeg), 1.5)));
            } else if (type.equals("relay")) {
                double centerDeg = json.optDouble("centerDeg", 0.0);
                if (Math.abs(centerDeg) > kMaxTargetDeg) return TunerHttpServer.Response.error(400, "centerDeg out of range");
                double[] bias = new double[4];
                JSONObject biasJson = json.optJSONObject("biasPower");
                for (int i = 0; i < 4; i++) {
                    Double b = biasJson == null ? null : readRanged(biasJson, podNames[i], kRangeRelayBias);
                    bias[i] = orDefault(b, 0.0);
                }
                test = PodTest.relay(id, json.toString(), Math.toRadians(centerDeg),
                        orDefault(readRanged(json, "amplitude", kRangeRelayAmplitude), 0.12),
                        Math.toRadians(orDefault(readRanged(json, "hysteresisDeg", kRangeRelayHysteresisDeg), 1.5)),
                        orDefault(readRanged(json, "settleSec", kRangeRelaySettleSec), 1.0),
                        orDefault(readRanged(json, "durationSec", kRangeRelayDurationSec), 3.0),
                        bias);
            } else {
                return TunerHttpServer.Response.error(400, "type must be ramp or relay");
            }
        } catch (IllegalArgumentException e) {
            return TunerHttpServer.Response.error(400, e.getMessage());
        }
        if (test.totalSec() > kMaxTrialSec) {
            return TunerHttpServer.Response.error(400, "test longer than " + kMaxTrialSec + " s");
        }

        commands.add(() -> startPodTest(test));
        return TunerHttpServer.Response.ok(String.format(Locale.US,
                "{\"ok\":true,\"trialId\":%d,\"totalSec\":%.3f}", test.id, test.totalSec()));
    }

    // =====================================================================
    // 8. 狀態 JSON / Telemetry
    // =====================================================================

    /** Heading hold 鎖住的目標（deg，-180 ~ 180）；沒在鎖方向時回傳 null，儀表板即時圖就不畫目標線 */
    private String headingTargetJson() {
        if (joystickCmd == null || !joystickCmd.isHoldingHeading()) return "null";
        double targetDeg = Math.toDegrees(SwerveModule.angleWrap(joystickCmd.getHeadingHoldTargetRad()));
        return String.format(Locale.US, "%.2f", targetDeg);
    }

    /** 每 kStateIntervalSec 秒產生一次狀態 JSON，給 HTTP 執行緒直接回傳 */
    private void publishState(boolean force) {
        if (!force && stateTimer.seconds() < kStateIntervalSec) return;
        stateTimer.reset();

        StringBuilder sb = new StringBuilder(1024);
        sb.append(String.format(Locale.US,
                "{\"ok\":true,\"mode\":\"%s\",\"started\":%b,\"loopHz\":%.1f,\"voltage\":%.2f,"
                        + "\"runtimeSec\":%.3f,\"targetDeg\":%.2f,\"runningTrialId\":%d,"
                        + "\"trialProgress\":%.3f,\"lastTrialId\":%d,\"gyro\":\"%s\",\"headingDeg\":%.2f,"
                        + "\"headingTargetDeg\":%s,\"headingHold\":%s,\"pods\":[",
                mode, started, loopHz, readVoltage(), getRuntime(), Math.toDegrees(targetRad),
                runningTrialId, runningTrialProgress, lastTrialId,
                swerve.getGyroType(), swerve.getHeadingDegrees(), headingTargetJson(), holdGainsJson));

        for (int i = 0; i < 4; i++) {
            SwerveModule m = modules[i];
            PidfGains g = m.getTurnPidf();
            double angleDeg = Math.toDegrees(m.getTurningPosition());
            double errorDeg = Math.toDegrees(SwerveModule.angleWrap(targetRad - m.getTurningPosition()));
            if (i > 0) sb.append(',');
            sb.append(String.format(Locale.US,
                    "{\"name\":\"%s\",\"angleDeg\":%.2f,\"errorDeg\":%.2f,\"power\":%.4f,"
                            + "\"kP\":%.5f,\"kI\":%.5f,\"kD\":%.5f,\"kF\":%.5f,\"offsetSource\":\"%s\"}",
                    podNames[i], angleDeg, errorDeg, m.getLastTurnPower(),
                    g.kP, g.kI, g.kD, g.kF, m.getOffsetSource()));
        }
        sb.append("]}");
        stateJson = sb.toString();
    }

    private void showTelemetry(boolean force) {
        if (!force && telemetryTimer.seconds() < kTelemetryIntervalSec) return;
        telemetryTimer.reset();

        if (serverError != null) {
            telemetry.addData("HTTP 錯誤", serverError);
        } else {
            telemetry.addData("網址", "http://192.168.43.1:%d", kHttpPort);
        }
        telemetry.addData("狀態", started ? mode.toString() : "INIT（按 START 才會轉）");
        telemetry.addData("迴圈", "%.0f Hz   電池 %.2f V", loopHz, readVoltage());
        telemetry.addData("目標", "%.1f°", Math.toDegrees(targetRad));
        telemetry.addData("Heading hold", "%s  車頭 %.1f°  kP=%.2f",
                swerve.getGyroType(), swerve.getHeadingDegrees(), holdGains.kP);
        for (SwerveModule m : modules) {
            PidfGains g = m.getTurnPidf();
            telemetry.addData(m.getName(), "%.1f°  pwr=%.2f  %s",
                    Math.toDegrees(m.getTurningPosition()), m.getLastTurnPower(), g);
        }
        telemetry.update();
    }

    // =====================================================================
    // 9. 工具方法
    // =====================================================================

    private void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        // * 清完快取緊接著讀一次四顆轉向編碼器（含合理檢查），這個 loop 都用這份角度
        // * Heading hold 測試時改由 swerve.periodic() 讀（它會讀編碼器 + 陀螺儀）
        // ! PIDF 測試不讀陀螺儀：Pinpoint 走 I2C，每圈多幾 ms，會改變 PIDF 測到的迴圈頻率
        if (mode == Mode.HEADING_TRIAL) {
            swerve.periodic();
        } else {
            for (SwerveModule m : modules) m.update();
        }
    }

    /** true = PIDF、heading hold 或開迴路測試進行中（HTTP 執行緒用） */
    private boolean isTrialRunning() {
        return publicMode == Mode.TRIAL || publicMode == Mode.HEADING_TRIAL || publicMode == Mode.PODTEST;
    }

    /** 讀一個範圍內的數值：沒給回傳 null；超出範圍丟錯 */
    private static Double readRanged(JSONObject json, String key, double[] range) {
        if (!json.has(key) || json.isNull(key)) return null;
        double v = json.optDouble(key, Double.NaN);
        if (Double.isNaN(v) || v < range[0] || v > range[1]) {
            throw new IllegalArgumentException(key + " must be " + range[0] + " ~ " + range[1]);
        }
        return v;
    }

    private void updateLoopHz() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (dt > 1e-4) loopHz = loopHz == 0 ? 1.0 / dt : loopHz * 0.95 + (1.0 / dt) * 0.05;
    }

    private double readVoltage() {
        return voltageSensor == null ? 0.0 : voltageSensor.getVoltage();
    }

    /** 讀一個增益：沒給回傳 null；超出 0 ~ max 丟錯 */
    private static Double readGain(JSONObject json, String key, double max) {
        if (!json.has(key) || json.isNull(key)) return null;
        double v = json.optDouble(key, Double.NaN);
        if (Double.isNaN(v) || v < 0 || v > max) {
            throw new IllegalArgumentException(key + " must be 0 ~ " + max);
        }
        return v;
    }

    private static double orDefault(Double value, double fallback) {
        return value == null ? fallback : value;
    }

    // =====================================================================
    // 10. 內部類別
    // =====================================================================

    private enum Mode { IDLE, HOLD, TRIAL, HEADING_TRIAL, PODTEST }

    /** 一次階躍測試：先在 start 角度穩定 settleSec，再依序跑每個 step，各維持 holdSec */
    private static final class Trial {
        final int id;
        final double startRad;
        final double[] stepsRad;
        final double holdSec;
        final double settleSec;
        final PidfGains[] gains = new PidfGains[4];
        final ElapsedTime timer = new ElapsedTime();
        final ArrayList<float[]> rows = new ArrayList<>(4096);
        double voltageStart;
        double voltageEnd;

        Trial(int id, double startRad, double[] stepsRad, double holdSec, double settleSec) {
            this.id = id;
            this.startRad = startRad;
            this.stepsRad = stepsRad;
            this.holdSec = holdSec;
            this.settleSec = settleSec;
        }

        double totalSec() {
            return settleSec + stepsRad.length * holdSec;
        }

        double targetRadAt(double t) {
            if (t < settleSec) return startRad;
            int index = (int) ((t - settleSec) / holdSec);
            return stepsRad[Math.min(index, stepsRad.length - 1)];
        }

        /** 整理成 JSON（rows 每列：tSec, targetDeg, 四顆 angleDeg, 四顆 power） */
        String toJson(String[] podNames) {
            StringBuilder sb = new StringBuilder(64 + rows.size() * 90);
            sb.append(String.format(Locale.US,
                    "{\"ok\":true,\"id\":%d,\"done\":true,\"startDeg\":%.3f,\"holdSec\":%.3f,"
                            + "\"settleSec\":%.3f,\"voltageStart\":%.2f,\"voltageEnd\":%.2f,\"stepsDeg\":[",
                    id, Math.toDegrees(startRad), holdSec, settleSec, voltageStart, voltageEnd));
            for (int i = 0; i < stepsRad.length; i++) {
                if (i > 0) sb.append(',');
                sb.append(String.format(Locale.US, "%.3f", Math.toDegrees(stepsRad[i])));
            }
            sb.append("],\"pods\":[");
            for (int i = 0; i < 4; i++) {
                if (i > 0) sb.append(',');
                sb.append('"').append(podNames[i]).append('"');
            }
            sb.append("],\"gains\":{");
            for (int i = 0; i < 4; i++) {
                if (i > 0) sb.append(',');
                sb.append(String.format(Locale.US,
                        "\"%s\":{\"kP\":%.5f,\"kI\":%.5f,\"kD\":%.5f,\"kF\":%.5f}",
                        podNames[i], gains[i].kP, gains[i].kI, gains[i].kD, gains[i].kF));
            }
            sb.append("},\"columns\":[\"tSec\",\"targetDeg\"");
            for (String n : podNames) sb.append(",\"").append(n).append("_angleDeg\"");
            for (String n : podNames) sb.append(",\"").append(n).append("_power\"");
            sb.append("],\"rows\":[");
            for (int r = 0; r < rows.size(); r++) {
                float[] row = rows.get(r);
                if (r > 0) sb.append(',');
                sb.append('[');
                for (int c = 0; c < row.length; c++) {
                    if (c > 0) sb.append(',');
                    // * 手動格式化比 String.format 快很多，資料量大時差很多
                    appendFixed(sb, row[c], c >= 6 ? 4 : 3);
                }
                sb.append(']');
            }
            sb.append("]}");
            return sb.toString();
        }

        /** 把小數用固定位數加到字串（避免 String.format 太慢） */
        private static void appendFixed(StringBuilder sb, float value, int decimals) {
            long scale = decimals == 4 ? 10000L : 1000L;
            long scaled = Math.round((double) value * scale);
            if (scaled < 0) {
                sb.append('-');
                scaled = -scaled;
            }
            sb.append(scaled / scale).append('.');
            String frac = Long.toString(scaled % scale);
            for (int i = frac.length(); i < decimals; i++) sb.append('0');
            sb.append(frac);
        }
    }

    /** Heading hold 測試的一個事件：step（目標直接改 delta）或 release（假搖桿轉一段後放開） */
    private static final class HeadingEvent {
        final boolean isStep;
        final double deltaRad;   // step：目標改變量，單位 rad
        final double stick;      // release：假旋轉搖桿 (-1 ~ 1)
        final double turnSec;    // release：推搖桿多久，單位 s
        final double holdSec;    // step：之後觀察多久；release：放開後觀察多久，單位 s
        final double startSec;   // 這個事件在測試中的開始時間，單位 s

        private HeadingEvent(boolean isStep, double deltaRad, double stick, double turnSec,
                             double holdSec, double startSec) {
            this.isStep = isStep;
            this.deltaRad = deltaRad;
            this.stick = stick;
            this.turnSec = turnSec;
            this.holdSec = holdSec;
            this.startSec = startSec;
        }

        static HeadingEvent step(double deltaRad, double holdSec, double startSec) {
            return new HeadingEvent(true, deltaRad, 0.0, 0.0, holdSec, startSec);
        }

        static HeadingEvent release(double stick, double turnSec, double holdSec, double startSec) {
            return new HeadingEvent(false, 0.0, stick, turnSec, holdSec, startSec);
        }

        double durationSec() {
            return isStep ? holdSec : turnSec + holdSec;
        }

        String toJson() {
            return isStep
                    ? String.format(Locale.US, "{\"type\":\"step\",\"deltaDeg\":%.3f,\"holdSec\":%.3f,\"startSec\":%.3f}",
                    Math.toDegrees(deltaRad), holdSec, startSec)
                    : String.format(Locale.US, "{\"type\":\"release\",\"stick\":%.3f,\"turnSec\":%.3f,"
                            + "\"holdSec\":%.3f,\"startSec\":%.3f}", stick, turnSec, holdSec, startSec);
        }
    }

    /** 一次 heading hold 測試：先鎖住目前方向 settleSec，再依序跑每個事件 */
    private static final class HeadingTrial {
        final int id;
        final double settleSec;
        final HeadingEvent[] events;
        final ElapsedTime timer = new ElapsedTime();
        final ArrayList<float[]> rows = new ArrayList<>(4096);
        HeadingHoldGains gains;
        double voltageStart;
        double voltageEnd;
        String fault = null;          // null = 正常結束
        int currentEvent = -1;        // -1 = 還在 settle
        double lastHeadingRad = 0.0;  // 單位 rad：上一圈的朝向（展開用）
        double unwrappedRad = 0.0;    // 單位 rad：相對起點的連續朝向

        HeadingTrial(int id, double settleSec, HeadingEvent[] events) {
            this.id = id;
            this.settleSec = settleSec;
            this.events = events;
        }

        double totalSec() {
            HeadingEvent last = events[events.length - 1];
            return last.startSec + last.durationSec();
        }

        /** 時間 t 落在第幾個事件（settle 期間回傳 -1） */
        int eventIndexAt(double t) {
            int index = -1;
            for (int i = 0; i < events.length; i++) {
                if (t >= events[i].startSec) index = i;
            }
            return index;
        }

        /** rows 每列：tSec, event, headingDeg, targetDeg, holding, omegaDegPerSec, stick */
        String toJson() {
            StringBuilder sb = new StringBuilder(256 + rows.size() * 48);
            sb.append(String.format(Locale.US,
                    "{\"ok\":true,\"id\":%d,\"done\":true,\"kind\":\"heading\",\"settleSec\":%.3f,"
                            + "\"voltageStart\":%.2f,\"voltageEnd\":%.2f,\"fault\":%s,\"gains\":%s,\"events\":[",
                    id, settleSec, voltageStart, voltageEnd,
                    fault == null ? "null" : "\"" + fault + "\"", gains.toJson()));
            for (int i = 0; i < events.length; i++) {
                if (i > 0) sb.append(',');
                sb.append(events[i].toJson());
            }
            sb.append("],\"columns\":[\"tSec\",\"event\",\"headingDeg\",\"targetDeg\",\"holding\","
                    + "\"omegaDegPerSec\",\"stick\"],\"rows\":[");
            for (int r = 0; r < rows.size(); r++) {
                float[] row = rows.get(r);
                if (r > 0) sb.append(',');
                sb.append('[');
                for (int c = 0; c < row.length; c++) {
                    if (c > 0) sb.append(',');
                    Trial.appendFixed(sb, row[c], 3);
                }
                sb.append(']');
            }
            sb.append("]}");
            return sb.toString();
        }
    }

    /** 一次開迴路測試：斜坡（量起動功率）或繼電器（量 Ku、Tu）；角度欄位一律 rad */
    private static final class PodTest {
        final int id;
        final boolean isRamp;
        final String paramsJson;     // 原始請求（原樣放回結果，方便對照）
        final ElapsedTime timer = new ElapsedTime();
        final ArrayList<float[]> rows = new ArrayList<>(4096);
        final double[] travelRad = new double[4];      // 單位 rad：這一段累計轉角
        final double[] prevAngleRad = new double[4];   // 單位 rad
        final double[] lastPower = new double[4];
        double voltageStart;
        double voltageEnd;
        String fault = null;

        // 斜坡
        double ratePerSec, maxPower, moveRad, rampSec;
        final double[] breakPos = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        final double[] breakNeg = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

        // 繼電器
        double centerRad, amplitude, hysteresisRad, settleSec, durationSec;
        double[] biasPower = new double[4];
        final double[] relaySign = {1.0, 1.0, 1.0, 1.0};

        private PodTest(int id, boolean isRamp, String paramsJson) {
            this.id = id;
            this.isRamp = isRamp;
            this.paramsJson = paramsJson;
        }

        static PodTest ramp(int id, String params, double ratePerSec, double maxPower, double moveRad) {
            PodTest t = new PodTest(id, true, params);
            t.ratePerSec = ratePerSec;
            t.maxPower = maxPower;
            t.moveRad = moveRad;
            t.rampSec = maxPower / ratePerSec;
            return t;
        }

        static PodTest relay(int id, String params, double centerRad, double amplitude, double hysteresisRad,
                             double settleSec, double durationSec, double[] biasPower) {
            PodTest t = new PodTest(id, false, params);
            t.centerRad = centerRad;
            t.amplitude = amplitude;
            t.hysteresisRad = hysteresisRad;
            t.settleSec = settleSec;
            t.durationSec = durationSec;
            t.biasPower = biasPower;
            return t;
        }

        double totalSec() {
            return isRamp ? 2 * rampSec + kRampGapSec : settleSec + durationSec;
        }

        /** rows 每列：tSec, targetDeg, 四顆 angleDeg, 四顆 power；斜坡另外附 breakaway（量不到是 null） */
        String toJson(String[] podNames) {
            StringBuilder sb = new StringBuilder(512 + rows.size() * 90);
            sb.append(String.format(Locale.US,
                    "{\"ok\":true,\"id\":%d,\"done\":true,\"kind\":\"podtest\",\"type\":\"%s\",\"params\":%s,"
                            + "\"voltageStart\":%.2f,\"voltageEnd\":%.2f,\"fault\":%s,\"pods\":[",
                    id, isRamp ? "ramp" : "relay", paramsJson, voltageStart, voltageEnd,
                    fault == null ? "null" : "\"" + fault + "\""));
            for (int i = 0; i < 4; i++) {
                if (i > 0) sb.append(',');
                sb.append('"').append(podNames[i]).append('"');
            }
            sb.append(']');
            if (isRamp) {
                sb.append(",\"breakaway\":{");
                for (int i = 0; i < 4; i++) {
                    if (i > 0) sb.append(',');
                    sb.append(String.format(Locale.US, "\"%s\":{\"pos\":%s,\"neg\":%s}",
                            podNames[i], numOrNull(breakPos[i]), numOrNull(breakNeg[i])));
                }
                sb.append('}');
            }
            sb.append(",\"columns\":[\"tSec\",\"targetDeg\"");
            for (String n : podNames) sb.append(",\"").append(n).append("_angleDeg\"");
            for (String n : podNames) sb.append(",\"").append(n).append("_power\"");
            sb.append("],\"rows\":[");
            for (int r = 0; r < rows.size(); r++) {
                float[] row = rows.get(r);
                if (r > 0) sb.append(',');
                sb.append('[');
                for (int c = 0; c < row.length; c++) {
                    if (c > 0) sb.append(',');
                    Trial.appendFixed(sb, row[c], c >= 6 ? 4 : 3);
                }
                sb.append(']');
            }
            sb.append("]}");
            return sb.toString();
        }

        private static String numOrNull(double v) {
            return Double.isNaN(v) ? "null" : String.format(Locale.US, "%.4f", v);
        }
    }
}
