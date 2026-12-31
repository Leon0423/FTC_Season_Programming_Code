package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.json.JSONException;
import org.json.JSONObject;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.core.teleop.JoystickDrive;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower.AutoGains;
import org.firstinspires.ftc.teamcode.Swerve.pedro.PedroConstants;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.DoubleConsumer;
import java.util.function.IntFunction;

/**
 * Swerve 調參：轉向、直走、鎖車頭、自寫自動、Pedro、飛輪、砲台全部在這一個 OpMode，用網頁一步一步做
 * ! 車子會真的動：周圍淨空，有人拿著 Driver Station 準備按 STOP
 * ! 調好的值只在這個 OpMode 裡有效，關掉就消失（零點除外，它存在 Control Hub）；
 * ! 網頁會記住並寫進電腦上的 Constants，重新安裝程式之後手動、自動才會用到
 */
@TeleOp(name = SwerveTuner.kOpModeName, group = "Swerve")
public class SwerveTuner extends LinearOpMode {

    // =====================================================================
    // 1. 常數（全部鎖死，不調）
    // =====================================================================

    static final String kOpModeName = "Swerve_Tuner";
    public static final int kHttpPort = 8099;

    // 1-0 調參網頁：樣式、程式、教學全部在這一個檔案裡
    private static final String kPageFile = "swerve_tuner/index.html";

    // 1-1 週期
    private static final double kSnapshotSec = 0.04;
    private static final double kTelemetrySec = 0.25;
    private static final int kMaxLiveRows = 400;              // 一次最多附幾筆即時資料

    // 1-2 增益上限：防止打錯一個字就變成全功率來回甩
    private static final double kMaxGainP = 3.0;              // 單位 power / rad
    private static final double kMaxGainD = 0.3;              // 單位 power / (rad/s)
    private static final double kMaxGainF = 0.9;              // 單位 power
    static final double kMaxHeadingP = 10.0;                  // 單位 (rad/s) / rad
    private static final double kMaxKsPower = 0.3;
    private static final double kMinKvPowerPerMps = 0.2;
    private static final double kMaxKvPowerPerMps = 2.0;
    private static final double kMaxPodOffsetMm = 400.0;
    private static final double kMaxPedroTranslationP = 1.0;  // 單位 power / in
    private static final double kMaxPedroHeadingP = 10.0;     // 單位 power / rad
    private static final double kMaxFlywheelP = 1000.0;
    private static final double kMaxFlywheelF = 60.0;         // 同上
    private static final double kMaxTurretP = 10.0;           // 單位 power / rad
    private static final double kMaxTurretD = 1.0;            // 單位 power / (rad/s)
    private static final double kMaxTurretF = 0.6;            // 單位 power
    private static final double kMaxTurretV = 1.0;            // 單位 power / (rad/s)

    // 1-3 斷線保護：測試中超過這麼久沒收到心跳（/api/status）就停
    private static final double kClientLostSec = 2.0;         // 只有輪子在轉
    private static final double kClientLostDrivingSec = 1.5;  // 整台車會動
    private static final double kPadSec = 1.0;                // 網頁離開這麼久

    // 1-4 一顆一顆轉輪子用的固定功率：看得清楚、也推得動就好
    private static final double kJogPower = 0.3;

    // 1-5 驅動馬達的電流上限，範圍 0.3 ~ 1；越小電壓掉越少，但太小起步慢、跑不到最高速，量到的極速會偏低
    private static final double kMaxPushPower = 0.4;

    // =====================================================================
    // 2. 欄位：硬體與參數（測試類別也會用）
    // =====================================================================

    SwerveSubsystem swerve;
    final SwerveModule[] modules = new SwerveModule[4];       // 順序 FL, FR, BL, BR（底盤建立的同一組）
    final String[] podNames = new String[4];
    final JoystickDrive drive = new JoystickDrive();
    AutoGains autoGains = AutoGains.defaults();
    final PedroConstants.Gains pedro = new PedroConstants.Gains();
    private double ksPower = DriveConstants.kDriveKsPower;
    private double kvPowerPerMps = DriveConstants.kDriveKvPowerPerMps;
    private double xPodOffsetMm = GyroConstants.kPinpointXPodOffsetMm;
    private double yPodOffsetMm = GyroConstants.kPinpointYPodOffsetMm;
    private boolean xPodReversed = isReversed(GyroConstants.kPinpointXPodDirection);
    private boolean yPodReversed = isReversed(GyroConstants.kPinpointYPodDirection);
    MechanismTests.Rig rig;                                    // 飛輪、砲台與它們的參數
    private List<LynxModule> hubs;

    // =====================================================================
    // 3. 欄位：控制狀態（只有主迴圈改）
    // =====================================================================

    double loopSec = 0.0;                    // 這一圈花多久
    private volatile TunerTest active = null;
    private volatile String othersText = "";
    private boolean coasting = false;        // true = 驅動馬達放鬆（/api/coast）
    private final TurnTests.EncoderWatch[] watches = new TurnTests.EncoderWatch[4];   // 電壓範圍、圈數、回授
    private int zeroCount = 0;
    private int padPod = -1;
    private boolean lastPadLeft, lastPadRight, lastPadSave, lastPadClear;
    private boolean padStopped;
    private long lastLoopNanos, lastSnapshotNanos, lastTelemetryNanos;
    private double loopHz = 0.0;             // 迴圈頻率（平滑後）

    // =====================================================================
    // 4. 欄位：跨執行緒（HTTP ↔ 主迴圈）
    // =====================================================================

    private final ConcurrentLinkedQueue<Runnable> commands = new ConcurrentLinkedQueue<>();
    private final AtomicBoolean busy = new AtomicBoolean(false);
    private final AtomicInteger stopCount = new AtomicInteger();
    final String session = Long.toHexString(System.currentTimeMillis());
    private int lastId = 0;                             // 最後一次測試的編號
    private volatile TunerTest running = null;          // 已接受、還沒跑完的測試
    private volatile TunerTest finished = null;         // 最後一次跑完的測試
    private volatile long heartbeatNanos;               // 上一次收到心跳
    private volatile double progress = 0.0;             // 測試進度，範圍 0 ~ 1
    private volatile String message = "";               // 上一次停止的原因
    private volatile boolean started = false;           // 已按 START 才允許出力
    private volatile Snapshot snapshot = null;
    private volatile String padMode = "";
    private volatile long padNanos;                     // 網頁上一次說「手把可以用」
    private volatile String serverError = null;

    // =====================================================================
    // 5. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        // 5-1 底盤、校正 IMU
        swerve = new SwerveSubsystem(hardwareMap);
        swerve.setMaxPushPower(kMaxPushPower);
        swerve.setVoltageCompensation(true);   // 調參一律當成 12 V 的電池，電量不同時結果才一樣
        for (int i = 0; i < 4; i++) {
            modules[i] = swerve.getModule(i);
            podNames[i] = modules[i].getName();
            watches[i] = new TurnTests.EncoderWatch();
        }
        if (!swerve.recalibrateImu()) message = "IMU 校正失敗：車子放穩不要動，重新按 INIT";

        // 5-1-1 飛輪、砲台：沒有裝也可以，網頁會跳過那一章
        rig = new MechanismTests.Rig(hardwareMap, isSimulated());

        // 5-2 Bulk read 改手動：每圈清一次快取，同一圈讀到的都是同一份資料
        // ! 要放在 SwerveSubsystem 之後，它的建構子會設成 AUTO
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        // 5-3 HTTP 伺服器
        try {
            readPage();
        } catch (IOException e) {
            serverError = "缺少 TeamCode/src/main/assets/" + kPageFile + "，搬程式時要一起複製";
        }
        refreshOthersText();
        lastLoopNanos = SwerveModule.nanoClock.getAsLong();
        TunerHttpServer server = new TunerHttpServer(httpPort(), this::handleRequest);
        try {
            server.start();
        } catch (Exception e) {
            serverError = "網路服務開不起來，重開 OpMode（" + e + "）";
        }

        // 5-4 INIT 只能看狀態、改參數
        try {
            while (opModeInInit()) runLoop();
            started = true;
            while (opModeIsActive()) runLoop();
        } finally {
            started = false;
            swerve.stopModules();
            rig.stop();   // ! 測到一半按 STOP 也會走到這裡：飛輪、砲台不能繼續轉
            server.stop();
        }
    }

    /** 每一圈最前面呼叫 */
    protected void beforeLoop() {
    }

    /** true = 電腦練習模式：網頁會提醒量到的數字不能抄回 Constants */
    protected boolean isSimulated() {
        return false;
    }

    /** 網頁開在哪個 port */
    protected int httpPort() {
        return kHttpPort;
    }

    /** 每一圈：讀感測器 → 執行電腦的命令 → 輸出 → 更新狀態 */
    private void runLoop() {
        beforeLoop();
        updateLoopTime();
        for (LynxModule hub : hubs) hub.clearBulkCache();
        swerve.periodic();
        rig.trackTurret();
        for (int i = 0; i < 4; i++) watches[i].update(modules[i], loopSec);

        TunerTest before = active;
        Runnable command;
        while ((command = commands.poll()) != null) command.run();
        if (active == null || active == before) runControl();

        if (secondsSince(lastSnapshotNanos) > kSnapshotSec) {
            lastSnapshotNanos = SwerveModule.nanoClock.getAsLong();
            snapshot = new Snapshot();
        }
        if (secondsSince(lastTelemetryNanos) > kTelemetrySec) {
            lastTelemetryNanos = SwerveModule.nanoClock.getAsLong();
            showTelemetry();
        }
    }

    // =====================================================================
    // 6. 控制輸出（主迴圈）
    // =====================================================================

    private void runControl() {
        if (active != null) {
            runTest(active);
        } else if (isPadOn()) {
            runPad();
        } else {
            swerve.stopModules();
        }
    }

    private boolean isPadOn() {
        return started && !padMode.isEmpty() && gamepad1 != null && secondsSince(padNanos) < kPadSec;
    }

    /** 接在 Driver Hub 上的手把 1，按鍵跟 Test_1、Test_2 一樣 */
    private void runPad() {
        // 6-1 選輪子：-1（四顆）→ 0 → 1 → 2 → 3 → -1
        if (gamepad1.dpad_right && !lastPadRight) padPod = padPod == 3 ? -1 : padPod + 1;
        if (gamepad1.dpad_left && !lastPadLeft) padPod = padPod == -1 ? 3 : padPod - 1;
        lastPadRight = gamepad1.dpad_right;
        lastPadLeft = gamepad1.dpad_left;

        // 6-2 存、清零點：只有零點那一步，其他步驟按到也沒事
        boolean zeroStep = padMode.equals("zero");
        // ! Start + A 是 Driver Hub 指定手把的組合鍵，不能當成存零點
        if (zeroStep && gamepad1.a && !gamepad1.start && !lastPadSave) saveZeros(padPod, false);
        if (zeroStep && gamepad1.x && !lastPadClear) saveZeros(padPod, true);
        lastPadSave = gamepad1.a;
        lastPadClear = gamepad1.x;
        if (padMode.equals("servo") && gamepad1.y) resetWatches();

        // 6-3 按住才轉
        // ! 按過 STOP 就要全部放開再重新按，不然下一圈又會轉起來
        double turn = gamepad1.right_bumper ? 1.0 : gamepad1.left_bumper ? -1.0 : 0.0, roll = gamepad1.b && !gamepad1.start ? 1.0 : 0.0;
        if (turn == 0.0 && roll == 0.0) padStopped = false;
        jog(padPod, padStopped ? 0.0 : turn, padStopped ? 0.0 : roll);
    }

    /** 直接給固定功率、不跑 PID */
    void jog(int pod, double turn, double roll) {
        for (int i = 0; i < 4; i++) {
            if (pod >= 0 && pod != i || turn == 0.0 && roll == 0.0) modules[i].stop();
            else if (turn != 0.0) modules[i].runTurnOpenLoop(kJogPower * Math.signum(turn));
            else modules[i].runDriveOnly(kJogPower * Math.signum(roll));
        }
    }

    private void resetWatches() {
        for (TurnTests.EncoderWatch watch : watches) watch.reset();
    }

    /** 測試的每一圈：先檢查該不該停，再輸出 */
    private void runTest(TunerTest test) {
        double tSec = secondsSince(test.startNanos);
        double silentSec = secondsSince(heartbeatNanos);
        if (silentSec > (test.movesRobot ? kClientLostDrivingSec : kClientLostSec)) {
            finish(test, String.format(Locale.US, "電腦斷線 %.1f 秒，已停止", silentSec));
        } else if (test.movesRobot && swerve.isPoseLost()) {
            finish(test, "讀不到 Pinpoint，已停止：檢查 I2C 線與里程輪線");
        } else if (tSec >= test.totalSec) {
            finish(test, test instanceof RouteTest ? "超過 " + (int) test.totalSec + " 秒，已停車" : null);
        } else {
            String fault = test.step(tSec);
            if (fault != null || test.isDone()) finish(test, fault);
            progress = tSec / test.totalSec;
            test.voltsMin = Math.min(test.voltsMin, swerve.getBatteryVolts());
        }
    }

    private void begin(TunerTest test) {
        // ! Wi-Fi 掉封包時，開始指令可能比 STOP 還晚到：電腦送出指令時看到的 STOP 次數不一樣就不開始
        if (isStale(test.stopCount)) {
            finish(test, "開始前已經收到 STOP，沒有執行");
            return;
        }
        setCoast(false);
        message = "";
        progress = 0.0;
        try {
            test.begin();
        } catch (JSONException | IllegalArgumentException e) {
            finish(test, "不能開始：" + e.getMessage());
            return;
        }
        refreshOthersText();   // 測試可能帶著新參數開始
        test.recordStart();
        test.startNanos = SwerveModule.nanoClock.getAsLong();
        active = test;
    }

    /** 結束測試：先停車，再把資料交給 HTTP 執行緒 */
    private void finish(TunerTest test, String fault) {
        test.end();
        swerve.stopModules();
        setCoast(false);
        test.fault = fault;
        test.voltsEnd = swerve.getBatteryVolts();
        message = fault == null ? "" : fault;
        active = null;
        // ! 順序不能換：先放結果、再清 running、最後才開放下一個測試
        finished = test;
        running = null;
        busy.set(false);
    }

    private void stopEverything() {
        padStopped = true;
        if (active != null) finish(active, "收到 STOP");
        setCoast(false);
        swerve.stopModules();
    }

    private void setCoast(boolean on) {
        coasting = on;
        for (SwerveModule module : modules) {
            module.setZeroPowerBehavior(on ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /** 輪子要先擺正朝前：現在的方向存成零點，寫進 Control Hub，重開機也在 */
    private void saveZeros(int pod, boolean clear) {
        swerve.stopModules();
        message = "";
        for (int i = 0; i < 4; i++) {
            if (pod >= 0 && pod != i) continue;
            if (clear) modules[i].clearSavedOffset();
            else if (!modules[i].saveCurrentAsOffset()) message = "零點存檔失敗，再按一次";
        }
        if (message.isEmpty()) zeroCount++;
        refreshOthersText();
    }

    // =====================================================================
    // 7. HTTP 請求處理
    // =====================================================================

    private TunerHttpServer.Response handleRequest(String method, String path, Map<String, String> query,
                                                   String body) throws JSONException, IOException {
        if (method.equals("GET")) return handleGet(path, query);

        // 7-1 STOP：不看內容、不看狀態，一律接受
        if (path.equals("/api/stop")) {
            stopCount.incrementAndGet();
            commands.add(this::stopEverything);   // 主迴圈下一圈就會執行
            return TunerHttpServer.Response.ok("{\"ok\":true,\"stopCount\":" + stopCount.get() + "}");
        }

        // 7-2 其他命令
        JSONObject json = new JSONObject(body.isEmpty() ? "{}" : body);
        int seenStops = json.optInt("stopCount", -1);
        // ! Wi-Fi 慢的時候，STOP 之前送的動作可能比 STOP 還晚到：不可以執行，也要讓網頁知道
        if (isStale(seenStops)) return TunerHttpServer.Response.error(409, "剛按過 STOP，再按一次");
        TunerTest test = createTest(path, json);
        if (test != null) return launch(test);
        switch (path) {
            case "/api/flywheel/set":
                return handleFlywheelSet(json);
            case "/api/turret/mark":
                return handleTurretMark(json);
            case "/api/stick":
                return handleStick(json);
            case "/api/gains":
                return handleGains(json);
            case "/api/coast":
                boolean on = json.optBoolean("on", true);
                return runWhenIdle(() -> {
                    if (on && isStale(seenStops)) return;
                    setCoast(on);
                });
            case "/api/zero":
                int zeroPod = json.has("pod") ? findPod(json.optString("pod")) : -1;
                boolean clear = json.optBoolean("clear", false);
                return runWhenIdle(() -> saveZeros(zeroPod, clear));
            case "/api/watch/reset":
                commands.add(this::resetWatches);
                return TunerHttpServer.Response.ok("{\"ok\":true}");
            default:
                return TunerHttpServer.Response.error(404, "沒有這個網址（POST）：" + path);
        }
    }

    /** 只讀資料 */
    private TunerHttpServer.Response handleGet(String path, Map<String, String> query) throws JSONException, IOException {
        if (path.equals("/")) return TunerHttpServer.Response.file("text/html", readPage());
        switch (path) {
            case "/api/state":
                if (query.containsKey("pad")) {
                    padMode = query.get("pad");
                    padNanos = SwerveModule.nanoClock.getAsLong();
                }
                return TunerHttpServer.Response.ok(stateJson());
            case "/api/status":
                return handleStatus(readInt(query, "id", null), readInt(query, "from", -1));
            case "/api/result":
                return handleResult(readInt(query, "id", null));
            default:
                return TunerHttpServer.Response.error(404, "沒有這個網址（GET）：" + path);
        }
    }

    /** 網址 → 要跑的測試；null = 不是測試 */
    private TunerTest createTest(String path, JSONObject json) throws JSONException {
        switch (path) {
            case "/api/ramp": return new TurnTests.Ramp(this, json);
            case "/api/trial": return new TurnTests.Pid(this, json);
            case "/api/breakaway": return new DriveTests.Breakaway(this, json);
            case "/api/drive": return new DriveTests.Straight(this, json);
            case "/api/heading": return new DriveTests.Heading(this, json);
            case "/api/pedro/hold": return new PedroTests.Hold(this, json);
            case "/api/pedro/run": return new PedroTests.Run(this, json);
            case "/api/pedro/dash": return new PedroTests.Dash(this, json);
            case "/api/pedro/brake": return new PedroTests.Brake(this, json);
            case "/api/flywheel/power": return new MechanismTests.FlywheelPower(this, json);
            case "/api/flywheel/speed": return new MechanismTests.FlywheelSpeed(this, json);
            case "/api/flywheel/live": return new MechanismTests.FlywheelLive(this, json);
            case "/api/turret/jog": return new MechanismTests.TurretJog(this, json);
            case "/api/turret/power": return new MechanismTests.TurretPower(this, json);
            case "/api/turret/speed": return new MechanismTests.TurretSpeed(this, json);
            case "/api/turret/pid": return new MechanismTests.TurretPid(this, json);
            case "/api/turret/track": return new MechanismTests.TurretTrack(this, json);
            case "/api/live": return new DriveTests.Live(this, json);
            case "/api/jog": return new DriveTests.Jog(this, json);
            case "/api/run": return new RouteTest(this, json);
            default: return null;
        }
    }

    /** 7-3 開始一個測試：檢查能不能跑 → 佔位 → 交給主迴圈 */
    private TunerHttpServer.Response launch(TunerTest test) throws JSONException {
        if (!started) return TunerHttpServer.Response.error(409, "還沒按 START（Driver Station）");
        Snapshot now = snapshot;
        if (test.movesRobot && (now == null || now.poseLost || !now.pinpointStatus.equals("READY"))) {
            return TunerHttpServer.Response.error(409, "Pinpoint 還沒準備好（"
                    + (now == null ? "?" : now.pinpointStatus) + "），整台車會動的測試不能跑");
        }
        String launchJson = test.launchJson();
        if (!busy.compareAndSet(false, true)) {
            return TunerHttpServer.Response.error(409, "已經有測試在跑，等它跑完或先送 stop");
        }
        test.id = ++lastId;
        heartbeatNanos = SwerveModule.nanoClock.getAsLong();
        running = test;
        commands.add(() -> begin(test));
        return TunerHttpServer.Response.ok(String.format(Locale.US,
                "{\"ok\":true,\"id\":%d,\"kind\":\"%s\",\"totalSec\":%.2f,\"session\":\"%s\",\"columns\":%s%s}",
                test.id, test.kind, test.totalSec, session, test.columnsJson(), launchJson));
    }

    /** 7-4 測試跑到哪 */
    private TunerHttpServer.Response handleStatus(int id, int from) {
        TunerTest now = running;   // ! 先讀 running 再讀 finished（跟 finish() 寫入的順序相反）
        TunerTest done = finished;
        boolean isRunning = now != null && id == now.id;
        if (isRunning) heartbeatNanos = SwerveModule.nanoClock.getAsLong();
        TunerTest test = isRunning ? now : done;
        if (test == null || id != test.id) return TunerHttpServer.Response.error(404, "沒有這個測試（只保留最後一次）");

        StringBuilder sb = new StringBuilder(256);
        sb.append(String.format(Locale.US, "{\"ok\":true,\"done\":%b,\"progress\":%.3f,\"session\":\"%s\"",
                !isRunning, isRunning ? progress : 1.0, session));
        if (from >= 0) {
            sb.append(",\"rows\":");
            test.appendRows(sb, from, kMaxLiveRows);
        }
        return TunerHttpServer.Response.ok(sb.append('}').toString());
    }

    /** 網頁的搖桿：直接交給正在跑的 Live（不排隊，下一圈就用到） */
    private TunerHttpServer.Response handleStick(JSONObject json) {
        TunerTest now = running;
        boolean withFlywheel = now instanceof MechanismTests.FlywheelLive;
        if (!(now instanceof DriveTests.Live || withFlywheel) || now.id != json.optInt("id", 0)) {
            return TunerHttpServer.Response.error(404, "遙控已經結束，放開搖桿再推一次");
        }
        Snapshot state = snapshot;
        if (withFlywheel && (state == null || state.poseLost || !state.pinpointStatus.equals("READY"))) {
            return TunerHttpServer.Response.error(409, "Pinpoint 還沒準備好，底盤不能開");
        }
        (withFlywheel ? ((MechanismTests.FlywheelLive) now).chassis : (DriveTests.Live) now).setStick(json);
        heartbeatNanos = SwerveModule.nanoClock.getAsLong();
        return TunerHttpServer.Response.ok(stateJson());
    }

    /** 網頁的飛輪拉桿：跟搖桿一樣直接交給正在跑的 FlywheelLive，不排隊 */
    private TunerHttpServer.Response handleFlywheelSet(JSONObject json) {
        TunerTest now = running;
        if (!(now instanceof MechanismTests.FlywheelLive) || now.id != json.optInt("id", 0)) {
            return TunerHttpServer.Response.error(404, "飛輪已經停了，再按一次「開始轉」");
        }
        ((MechanismTests.FlywheelLive) now).set(json);
        return TunerHttpServer.Response.ok("{\"ok\":true}");
    }

    private TunerHttpServer.Response handleResult(int id) {
        TunerTest done = finished;
        if (done == null || id != done.id) {
            return TunerHttpServer.Response.error(404, "這個測試還沒跑完，或已經被新的測試取代");
        }
        return TunerHttpServer.Response.ok(done.toJson());
    }

    /** 只改參數，全部都可以不寫（不寫 = 不改） */
    private TunerHttpServer.Response handleGains(JSONObject json) throws JSONException {
        List<Runnable> changes = new ArrayList<>();   // ! 全部檢查過才一起套用，不會只改一半
        PidfGains[] turnGains = parseTurnGains(json);
        JSONObject halfPods = json.optJSONObject("halfPower");
        for (int i = 0; i < 4 && halfPods != null; i++) {
            addChange(changes, halfPods, podNames[i], 0.02, 0.8, modules[i]::setTurnHalfSpeedPower);
        }
        addChange(changes, json, "ksPower", 0.0, kMaxKsPower, v -> ksPower = v);
        addChange(changes, json, "kvPowerPerMps", kMinKvPowerPerMps, kMaxKvPowerPerMps, v -> kvPowerPerMps = v);
        addChange(changes, json, "headingKP", 0.0, kMaxHeadingP, v -> drive.headingHoldKp = v);
        addChange(changes, json, "xPodOffsetMm", -kMaxPodOffsetMm, kMaxPodOffsetMm, v -> xPodOffsetMm = v);
        addChange(changes, json, "yPodOffsetMm", -kMaxPodOffsetMm, kMaxPodOffsetMm, v -> yPodOffsetMm = v);
        addChange(changes, json, "pedroTranslationP", 0.0, kMaxPedroTranslationP, v -> pedro.translationP = v);
        addChange(changes, json, "pedroHeadingP", 0.0, kMaxPedroHeadingP, v -> pedro.headingP = v);
        addChange(changes, json, "pedroMaxSpeedInPerSec", 5.0, 300.0, v -> pedro.maxSpeedInPerSec = v);
        addChange(changes, json, "pedroNaturalDecelInPerSec2", 5.0, 1000.0, v -> pedro.naturalDecelInPerSec2 = v);
        addChange(changes, json, "pedroBrakeDelaySec", 0.0, 1.0, v -> pedro.brakeDelaySec = v);
        addChange(changes, json, "pedroBrakeDecelInPerSec2", 5.0, 1000.0, v -> pedro.brakeDecelInPerSec2 = v);
        addChange(changes, json, "pedroTurnBrakeDelaySec", 0.0, 1.0, v -> pedro.turnBrakeDelaySec = v);
        addChange(changes, json, "pedroTurnBrakeDecelRadPerSec2", 1.0, 1000.0, v -> pedro.turnBrakeDecelRadPerSec2 = v);
        addChange(changes, json, "flywheelP", 0.0, kMaxFlywheelP, v -> rig.flywheelP = v);
        addChange(changes, json, "flywheelF", 0.0, kMaxFlywheelF, v -> rig.flywheelF = v);
        addChange(changes, json, "turretP", 0.0, kMaxTurretP, v -> rig.turretP = v);
        addChange(changes, json, "turretD", 0.0, kMaxTurretD, v -> rig.turretD = v);
        addChange(changes, json, "turretF", 0.0, kMaxTurretF, v -> rig.turretF = v);
        addChange(changes, json, "turretV", 0.0, kMaxTurretV, v -> rig.turretV = v);
        addChange(changes, json, "turretDeadbandDeg", 0.2, 5.0, v -> rig.turretDeadbandDeg = v);
        addChange(changes, json, "turretMaxPower", 0.1, 1.0, v -> rig.turretMaxPower = v);
        addChange(changes, json, "turretOffsetDeg", 0.0, 360.0, v -> rig.turretOffsetDeg = v);
        addChange(changes, json, "turretMinDeg", -360.0, 0.0, v -> rig.turretMinDeg = v);
        addChange(changes, json, "turretMaxDeg", 0.0, 360.0, v -> rig.turretMaxDeg = v);
        if (json.has("turretMinDeg") || json.has("turretMaxDeg")) {
            double min = json.optDouble("turretMinDeg", rig.turretMinDeg), max = json.optDouble("turretMaxDeg", rig.turretMaxDeg);
            String problem = max - min == 360.0 ? "" : MechanismTests.Rig.rangeProblem(min, max);   // 360 = 還沒量
            if (!problem.isEmpty()) return TunerHttpServer.Response.error(400, "砲台：" + problem);
        }
        List<Runnable> hardwareChanges = parseHardwareChanges(json);
        if (busy.get() && !hardwareChanges.isEmpty()) {
            return TunerHttpServer.Response.error(409, "輪子在動，不能改方向與電壓範圍：先按 STOP");
        }
        JSONObject auto = json.optJSONObject("auto");
        RouteTest.applyGains(AutoGains.defaults(), auto);
        if (busy.get() && !isLive(running)) return TunerHttpServer.Response.error(409, "測試進行中，不能改參數");
        commands.add(() -> {
            if (active != null && !isLive(active)) return;
            applyTurnGains(turnGains);
            if (active == null) for (Runnable change : hardwareChanges) change.run();
            for (Runnable change : changes) change.run();
            if (json.has("ksPower") || json.has("kvPowerPerMps")) swerve.setDriveFeedforward(ksPower, kvPowerPerMps);
            if (json.has("xPodOffsetMm") || json.has("yPodOffsetMm")) swerve.setPodOffsetsMm(xPodOffsetMm, yPodOffsetMm);
            rig.applyGains();
            RouteTest.applyGains(autoGains, auto);
            refreshOthersText();
        });
        return TunerHttpServer.Response.ok("{\"ok\":true}");
    }

    /** 有寫這個參數才檢查範圍並加進 changes */
    private static void addChange(List<Runnable> changes, JSONObject json, String key, double min, double max, DoubleConsumer setter) {
        Double value = optRange(json, key, min, max);
        if (value != null) changes.add(() -> setter.accept(value));
    }

    /** 方向與電壓範圍：只列真的有變的（會停車，所以測試中不能改） */
    private List<Runnable> parseHardwareChanges(JSONObject json) {
        List<Runnable> changes = new ArrayList<>();
        JSONObject drivePods = json.optJSONObject("driveReversed"), servoPods = json.optJSONObject("servoReversed");
        JSONObject minPods = json.optJSONObject("minVolts"), maxPods = json.optJSONObject("maxVolts");
        for (int i = 0; i < 4; i++) {
            SwerveModule module = modules[i];
            boolean wasDrive = module.isDriveReversed(), wasServo = module.isServoReversed();
            if (drivePods != null && drivePods.optBoolean(podNames[i], wasDrive) != wasDrive) changes.add(() -> module.setDriveReversed(!wasDrive));
            if (servoPods != null && servoPods.optBoolean(podNames[i], wasServo) != wasServo) changes.add(() -> module.setServoReversed(!wasServo));
            Double min = minPods == null ? null : optRange(minPods, podNames[i], 0.0, 1.0);
            Double max = maxPods == null ? null : optRange(maxPods, podNames[i], 2.0, 3.5);
            double minVolts = min != null ? min : module.getAnalogMinVolts(), maxVolts = max != null ? max : module.getAnalogMaxVolts();
            if (minVolts != module.getAnalogMinVolts() || maxVolts != module.getAnalogMaxVolts()) changes.add(() -> module.setAnalogRange(minVolts, maxVolts));
        }
        boolean xReversed = json.optBoolean("xPodReversed", xPodReversed), yReversed = json.optBoolean("yPodReversed", yPodReversed);
        if (xReversed != xPodReversed || yReversed != yPodReversed) {
            changes.add(() -> {
                xPodReversed = xReversed;
                yPodReversed = yReversed;
                swerve.setPodsReversed(xReversed, yReversed);
            });
        }
        return changes;
    }

    private static boolean isLive(TunerTest test) {
        return test instanceof DriveTests.Live || test instanceof MechanismTests.FlywheelLive;
    }

    private TunerHttpServer.Response handleTurretMark(JSONObject json) {
        int point = json.optInt("point", -1);
        if (rig.turret == null) return TunerHttpServer.Response.error(400, "找不到砲台的伺服或編碼器");
        if (point < 0 || point > 2) return TunerHttpServer.Response.error(400, "point 要是 0（正中間）、1 或 2（兩端）");
        if (point > 0 && !rig.hasCenterMark()) return TunerHttpServer.Response.error(409, "先記正中間，再記兩端");
        return runWhenIdle(() -> {
            rig.mark(point);
            refreshOthersText();
        });
    }

    /** true = 電腦送出這個動作之後又收到過 STOP */
    private boolean isStale(int seenStops) {
        return seenStops >= 0 && seenStops != stopCount.get();
    }

    /** 7-6 沒有測試在跑時才執行的命令 */
    private TunerHttpServer.Response runWhenIdle(Runnable command) {
        if (!started) return TunerHttpServer.Response.error(409, "還沒按 START（Driver Station）");
        if (busy.get()) return TunerHttpServer.Response.error(409, "測試進行中");
        commands.add(() -> {
            if (active == null) command.run();
        });
        return TunerHttpServer.Response.ok("{\"ok\":true}");
    }

    /** 7-7 調參網頁 */
    private byte[] readPage() throws IOException {
        try (InputStream in = hardwareMap.appContext.getAssets().open(kPageFile)) {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] buffer = new byte[16 * 1024];
            int n;
            while ((n = in.read(buffer)) > 0) out.write(buffer, 0, n);
            return out.toByteArray();
        }
    }

    // =====================================================================
    // 8. 參數
    // =====================================================================

    void applyTurnGains(PidfGains[] gains) {
        for (int i = 0; i < 4; i++) {
            if (gains[i] != null) modules[i].setTurnPidf(gains[i]);
        }
    }

    /** 輪子的代號 → 第幾顆 */
    int findPod(String name) {
        for (int i = 0; i < 4; i++) if (podNames[i].equals(name)) return i;
        throw new IllegalArgumentException("沒有這顆輪子：" + name);
    }

    double getKsPower() {
        return ksPower;
    }

    /** {"FL":{"kP":..,"kD":..,"kF":..}, ...} → 陣列 */
    PidfGains[] parseTurnGains(JSONObject json) throws JSONException {
        PidfGains[] gains = new PidfGains[4];
        for (int i = 0; i < 4; i++) {
            if (!json.has(podNames[i])) continue;
            JSONObject pod = json.getJSONObject(podNames[i]);
            gains[i] = new PidfGains(TunerTest.readRange(pod, "kP", 0.0, kMaxGainP, null),
                    TunerTest.readRange(pod, "kD", 0.0, kMaxGainD, null),
                    TunerTest.readRange(pod, "kF", 0.0, kMaxGainF, null));
        }
        return gains;
    }

    /** 沒寫回傳 null（不改），超出範圍丟例外 */
    private static Double optRange(JSONObject json, String key, double min, double max) {
        return json.has(key) ? TunerTest.readRange(json, key, min, max, null) : null;
    }

    // =====================================================================
    // 9. 狀態 JSON
    // =====================================================================

    /** 某一瞬間的狀態：主迴圈只抄數字，轉成文字的工作留給 HTTP 執行緒 */
    private final class Snapshot {
        final String mode = active != null ? active.kind.toUpperCase(Locale.US)
                : coasting ? "COAST" : "IDLE";
        final double hz = loopHz;
        final double volts = swerve.getBatteryVolts();
        final Pose2d pose = swerve.getPose();
        final boolean poseLost = swerve.isPoseLost();
        final String pinpointStatus = swerve.getPinpointStatus();
        final boolean hubHeading = swerve.isHubHeadingOk();   // true = 車頭方向現在來自 Control Hub IMU
        final double speedMps = swerve.getSpeedMps();
        final double[] angleRad = new double[4];
        final double[] power = new double[4];
        final double[] drivePower = new double[4];
        final boolean[] offsetSaved = new boolean[4];
        final double[] rawRad = new double[4];               // 還沒扣零點的角度
        final double[] volts4 = new double[4], minVolts = new double[4], maxVolts = new double[4];
        final double[] upTurns = new double[4], downTurns = new double[4];
        final String[] feedback = new String[4];
        final int zeros = zeroCount;
        final String pad = !isPadOn() ? null : padPod < 0 ? "ALL" : podNames[padPod];   // null = 手把沒有作用
        final double flywheelRpm = rig.flywheel != null ? rig.flywheel.getCurrentRpm() : 0.0;
        final double turretDeg = rig.turret != null ? rig.turret.getAngleDeg() : 0.0;
        final double turretRawDeg = rig.turret != null ? rig.turret.getRawDeg() : 0.0;
        final double turretVolts = rig.turret != null ? rig.turret.getEncoderVolts() : 0.0;
        final PidfGains[] gains = new PidfGains[4];
        final String others = othersText;

        Snapshot() {
            for (int i = 0; i < 4; i++) {
                angleRad[i] = modules[i].getAngleRad();
                power[i] = modules[i].getLastTurnPower();
                drivePower[i] = modules[i].getLastDrivePower();
                offsetSaved[i] = modules[i].isOffsetSaved();
                gains[i] = modules[i].getTurnPidf();
                rawRad[i] = modules[i].getRawAngleRad();
                volts4[i] = watches[i].volts;
                minVolts[i] = watches[i].minVolts;
                maxVolts[i] = watches[i].maxVolts;
                upTurns[i] = watches[i].upTurns;
                downTurns[i] = watches[i].downTurns;
                feedback[i] = watches[i].feedback();
            }
        }
    }

    private String stateJson() {
        Snapshot now = snapshot;
        if (now == null) return "{\"ok\":true,\"opmode\":\"" + kOpModeName + "\",\"mode\":\"BOOT\",\"started\":false}";
        // ! 剛接受測試、主迴圈還沒開始跑：不能說 IDLE，不然電腦會以為已經停了
        TunerTest test = running;
        String mode = busy.get() && test != null && active == null ? "STARTING" : now.mode;
        StringBuilder sb = new StringBuilder(1536);
        // 9-1 狀態
        sb.append(String.format(Locale.US,
                "{\"ok\":true,\"opmode\":\"%s\",\"robot\":\"" + RobotConfig.current.name + "\",\"session\":\"%s\",\"simulated\":%b,\"mode\":\"%s\",\"started\":%b,"
                        + "\"message\":%s,\"stopCount\":%d,\"runningId\":%d,\"progress\":%.3f,"
                        + "\"loopHz\":%.1f,\"loopMs\":%.1f,\"voltage\":%.2f,\"pinpoint\":\"%s\",\"speedMps\":%.3f,"
                        + "\"headingDeg\":%.2f,\"pose\":{\"xIn\":%.3f,\"yIn\":%.3f,\"headingDeg\":%.2f},",
                kOpModeName, session, isSimulated(), mode, started, TunerHttpServer.quote(message), stopCount.get(),
                test == null ? 0 : test.id, progress, now.hz, now.hz > 0.0 ? 1000.0 / now.hz : 0.0, now.volts,
                now.pinpointStatus, now.speedMps, Math.toDegrees(now.pose.getHeading()),
                DistanceUnit.METER.toInches(now.pose.getX()), DistanceUnit.METER.toInches(now.pose.getY()),
                Math.toDegrees(now.pose.getHeading())));
        // 9-2 目前的參數與 Constants 裡的參數
        sb.append(now.others).append(String.format(Locale.US,
                ",\"hubHeading\":%b,\"hasFlywheel\":%b,\"flywheelRpm\":%.0f,\"hasTurret\":%b,\"turretDeg\":%.1f,"
                        + "\"turretRawDeg\":%.1f,\"turretVolts\":%.3f,\"zeroCount\":%d,\"pad\":%s",
                now.hubHeading, rig.flywheel != null, now.flywheelRpm, rig.turret != null, now.turretDeg, now.turretRawDeg, now.turretVolts,
                now.zeros, now.pad == null ? "null" : TunerHttpServer.quote(now.pad)));
        sb.append(",\"constants\":").append(kConstantsJson).append(",\"pods\":[");
        // 9-3 四顆輪子
        for (int i = 0; i < 4; i++) {
            sb.append(i == 0 ? "" : ",").append(String.format(Locale.US,
                    "{\"name\":\"%s\",\"angleDeg\":%.2f,\"power\":%.3f,\"drivePower\":%.3f,\"offsetSaved\":%b,%s,"
                            + "\"rawDeg\":%.2f,\"volts\":%.3f,\"seenMin\":%s,\"seenMax\":%s,\"turns\":[%.2f,%.2f],\"feedback\":\"%s\"}",
                    podNames[i], Math.toDegrees(now.angleRad[i]), now.power[i], now.drivePower[i], now.offsetSaved[i],
                    gainsFields(now.gains[i]), Math.toDegrees(now.rawRad[i]), now.volts4[i], voltsText(now.minVolts[i]),
                    voltsText(now.maxVolts[i]), now.upTurns[i], now.downTurns[i], now.feedback[i]));
        }
        return sb.append("]}").toString();
    }

    /** Constants 裡寫的值（目前安裝在機器上的版本） */
    private static final String kConstantsJson = buildConstantsJson();

    private static String buildConstantsJson() {
        StringBuilder sb = new StringBuilder("{").append(othersJson(OIConstants.kHeadingHoldP,
                DriveConstants.kDriveKsPower, DriveConstants.kDriveKvPowerPerMps,
                GyroConstants.kPinpointXPodOffsetMm, GyroConstants.kPinpointYPodOffsetMm,
                new PedroConstants.Gains(), AutoGains.defaults())).append(',').append(MechanismTests.Rig.constantsText());
        sb.append(',').append(hardwareText(i -> DriveConstants.kAllPods[i].driveMotorReversed, i -> DriveConstants.kAllPods[i].turnServoReversed,
                i -> DriveConstants.kAllPods[i].analogMinVolts, i -> DriveConstants.kAllPods[i].analogMaxVolts,
                i -> DriveConstants.kAllPods[i].turnHalfSpeedPower, i -> DriveConstants.kAllPods[i].fallbackOffsetDeg,
                isReversed(GyroConstants.kPinpointXPodDirection), isReversed(GyroConstants.kPinpointYPodDirection)));
        sb.append(String.format(Locale.US, ",\"pedroHeadingDriveRatio\":%.2f,\"pedroBrakeAtEnd\":%b,"
                        + "\"pedroTranslationToleranceIn\":%.2f,\"pedroHeadingToleranceDeg\":%.2f,\"pedroCosineScale\":%b",
                PedroConstants.kHeadingDriveRatio, PedroConstants.kBrakeAtEnd, PedroConstants.kTranslationalDeviationToleranceIn,
                PedroConstants.kHeadingDeviationToleranceDeg, PedroConstants.kCosineScale));
        sb.append(String.format(Locale.US, ",\"lowBatteryVolts\":%.1f,\"hubImu\":%b,\"hubLogo\":\"%s\",\"hubUsb\":\"%s\",\"pods\":{",
                DriveConstants.kLowBatteryVolts,
                GyroConstants.kUseControlHubImu, GyroConstants.kControlHubLogoFacing, GyroConstants.kControlHubUsbFacing));
        for (int i = 0; i < 4; i++) {
            sb.append(i == 0 ? "\"" : ",\"").append(DriveConstants.kAllPods[i].podName).append("\":{")
                    .append(gainsFields(DriveConstants.kAllPods[i].turnPidf)).append('}');
        }
        return sb.append("}}").toString();
    }

    /** 四顆轉向增益以外的參數 */
    private static String othersJson(double headingKp, double ks, double kv, double xOffsetMm,
                                     double yOffsetMm, PedroConstants.Gains pedro, AutoGains auto) {
        return String.format(Locale.US, "\"headingKP\":%.3f,\"ksPower\":%.4f,\"kvPowerPerMps\":%.4f,"
                        + "\"xPodOffsetMm\":%.2f,\"yPodOffsetMm\":%.2f,"
                        + "\"pedroTranslationP\":%.3f,\"pedroHeadingP\":%.3f,\"pedroMaxSpeedInPerSec\":%.1f,"
                        + "\"pedroNaturalDecelInPerSec2\":%.1f,\"pedroBrakeDelaySec\":%.3f,\"pedroBrakeDecelInPerSec2\":%.1f,"
                        + "\"pedroTurnBrakeDelaySec\":%.3f,\"pedroTurnBrakeDecelRadPerSec2\":%.1f,\"auto\":%s",
                headingKp, ks, kv, xOffsetMm, yOffsetMm, pedro.translationP, pedro.headingP,
                pedro.maxSpeedInPerSec, pedro.naturalDecelInPerSec2, pedro.brakeDelaySec, pedro.brakeDecelInPerSec2,
                pedro.turnBrakeDelaySec, pedro.turnBrakeDecelRadPerSec2,
                RouteTest.gainsText(auto));
    }

    /** 參數改了就呼叫（只在主迴圈） */
    private void refreshOthersText() {
        othersText = othersJson(drive.headingHoldKp, ksPower, kvPowerPerMps,
                xPodOffsetMm, yPodOffsetMm, pedro, autoGains)
                + "," + rig.gainsText() + "," + rig.marksText() + "," + hardwareText(i -> modules[i].isDriveReversed(),
                i -> modules[i].isServoReversed(), i -> modules[i].getAnalogMinVolts(), i -> modules[i].getAnalogMaxVolts(),
                i -> modules[i].getTurnHalfSpeedPower(), i -> Math.toDegrees(modules[i].getOffsetRad()), xPodReversed, yPodReversed);
    }

    /** 方向、電壓範圍、半速功率、零點："driveReversed":{"FL":true,...},... */
    private static String hardwareText(IntFunction<Object> driveReversed, IntFunction<Object> servoReversed, IntFunction<Object> minVolts,
                                       IntFunction<Object> maxVolts, IntFunction<Object> halfPower, IntFunction<Object> offsetDeg, boolean xReversed, boolean yReversed) {
        return podsText("driveReversed", "%b", driveReversed) + podsText("servoReversed", "%b", servoReversed)
                + podsText("minVolts", "%.4f", minVolts) + podsText("maxVolts", "%.4f", maxVolts) + podsText("halfPower", "%.4f", halfPower)
                + podsText("offsetDeg", "%.2f", offsetDeg)
                + "\"xPodReversed\":" + xReversed + ",\"yPodReversed\":" + yReversed;
    }

    private static String podsText(String key, String format, IntFunction<Object> valueOf) {
        StringBuilder sb = new StringBuilder("\"").append(key).append("\":{");
        for (int i = 0; i < 4; i++) {
            sb.append(i == 0 ? "\"" : ",\"").append(DriveConstants.kAllPods[i].podName).append("\":")
                    .append(String.format(Locale.US, format, valueOf.apply(i)));
        }
        return sb.append("},").toString();
    }

    private static boolean isReversed(GoBildaPinpointDriver.EncoderDirection direction) {
        return direction == GoBildaPinpointDriver.EncoderDirection.REVERSED;
    }

    /** 電壓 (V) */
    private static String voltsText(double volts) {
        return Double.isNaN(volts) ? "null" : String.format(Locale.US, "%.4f", volts);
    }

    private static String gainsFields(PidfGains g) {
        return String.format(Locale.US, "\"kP\":%.4f,\"kD\":%.4f,\"kF\":%.4f", g.kP, g.kD, g.kF);
    }

    /** 四顆的轉向增益，寫成 {"FL":{...},...} */
    String turnGainsJson(PidfGains[] gains) {
        StringBuilder sb = new StringBuilder("{");
        for (int i = 0; i < 4; i++) {
            sb.append(i == 0 ? "\"" : ",\"").append(podNames[i]).append("\":{")
                    .append(gainsFields(gains[i] == null ? modules[i].getTurnPidf() : gains[i])).append('}');
        }
        return sb.append('}').toString();
    }

    // =====================================================================
    // 10. Telemetry
    // =====================================================================

    /** Driver Station：第一行是現在的狀態，最多 5 行 */
    private void showTelemetry() {
        String status;
        if (!started) status = "請按 START（按了輪子才會轉）";
        else if (active != null) status = active.movesRobot ? "! 測試中，車會動，請讓開"
                : active instanceof MechanismTests.FlywheelLive ? "! 測試中，飛輪在轉、車也會動，請讓開"
                : active.kind.startsWith("flywheel") ? "! 測試中，飛輪在轉，手不要靠近"
                : active.kind.startsWith("turret") ? "! 測試中，砲台會轉，手不要靠近" : "測試中，輪子會轉";
        else if (isPadOn()) status = "手把：←/→ 選輪子（" + (padPod < 0 ? "四顆" : podNames[padPod]) + "）  RB/LB 轉伺服  B 往前滾"
                + (padMode.equals("zero") ? "  A 存零點  X 清掉" : padMode.equals("servo") ? "  Y 重量電壓" : "");
        else if (coasting) status = "馬達放鬆中，可以用手推車";
        else status = message.isEmpty() ? "等網頁下指令" : message + "（等下一個指令）";
        telemetry.addLine(status);

        telemetry.addLine(serverError == null ? "網頁 http://192.168.43.1:" + kHttpPort
                : "! 調參網頁不能用：" + serverError);
        telemetry.addLine(String.format(Locale.US, "電池 %.1f V   迴圈 %.0f Hz", swerve.getBatteryVolts(), loopHz));
        StringBuilder angles = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            angles.append(String.format(Locale.US, "%s %.1f°   ", podNames[i], Math.toDegrees(modules[i].getAngleRad())));
        }
        telemetry.addLine(angles.toString());
        if (swerve.isPoseLost()) telemetry.addLine("! 讀不到 Pinpoint：車會動的測試不能跑");
        telemetry.update();
    }

    // =====================================================================
    // 11. 工具方法
    // =====================================================================

    static double secondsSince(long nanos) {
        return (SwerveModule.nanoClock.getAsLong() - nanos) / 1e9;
    }

    private void updateLoopTime() {
        loopSec = secondsSince(lastLoopNanos);
        lastLoopNanos = SwerveModule.nanoClock.getAsLong();
        if (loopSec > 1e-4) loopHz = loopHz == 0.0 ? 1.0 / loopSec : loopHz * 0.95 + 0.05 / loopSec;
    }

    /** 網址上的整數參數 */
    private static int readInt(Map<String, String> query, String key, Integer fallback) {
        String text = query.get(key);
        if (text == null && fallback != null) return fallback;
        try {
            return Integer.parseInt(text);
        } catch (NumberFormatException e) {
            throw new IllegalArgumentException("網址要有 " + key + "=數字");
        }
    }
}
