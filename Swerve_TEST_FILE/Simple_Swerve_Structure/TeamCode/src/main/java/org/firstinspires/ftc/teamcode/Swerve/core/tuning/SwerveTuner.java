package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.json.JSONException;
import org.json.JSONObject;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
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
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Swerve 調參：轉向、直走、鎖車頭、自寫自動、Pedro、飛輪、砲台全部在這一個 OpMode，用網頁一步一步做
 *
 *   用法：
 *     1. Driver Station 選 Swerve_Tuner → INIT（車子靜止約 1 s）→ START
 *     2. 電腦在 Android Studio 上方選「DesktopSim」按 ▶，選「接真的機器」：插 USB 線或連 Control Hub 的 Wi-Fi 都可以
 *        平板連 Control Hub 的 Wi-Fi，瀏覽器直接開 http://192.168.43.1:8099
 *     沒有機器時：一樣開 DesktopSim，選「模擬練習」，網頁跟這個 OpMode 一模一樣，車子換成模擬的
 *
 *   HTTP API（一次只能跑一個測試，正在跑時再送會收到 409）：
 *     GET  /                     調參網頁（TeamCode/src/main/assets/swerve_tuner）
 *     POST /api/ramp             轉向掃描，見 TurnTests.Ramp
 *     POST /api/trial            轉向 PID，見 TurnTests.Pid
 *     POST /api/spin             轉向等速轉，見 TurnTests.Spin
 *     POST /api/breakaway        車子起動功率，見 DriveTests.Breakaway
 *     POST /api/drive            直走，見 DriveTests.Straight
 *     POST /api/heading          鎖車頭，見 DriveTests.Heading
 *     POST /api/offsets          里程計位置，見 DriveTests.PodOffsets
 *     POST /api/run              自寫自動 的路線，見 RouteTest
 *     POST /api/live             開始用網頁的搖桿開車，見 DriveTests.Live；之後一直送 /api/stick
 *     POST /api/stick            {"id":n,"seq":k,"x":..,"y":..,"turn":..}  搖桿；回答就是目前狀態；飛輪轉的時候（/api/flywheel/live）也可以送
 *     POST /api/pedro/hold、/api/pedro/run、/api/pedro/dash、/api/pedro/brake   見 PedroTests
 *     POST /api/flywheel/power、/api/flywheel/speed、/api/turret/power、/api/turret/pid、/api/turret/track
 *                                飛輪與砲台，見 MechanismTests；車上沒有這個機構會收到 400
 *     POST /api/flywheel/live    {"rpm":x}  飛輪開始轉，見 MechanismTests.FlywheelLive；之後用下一個改轉速
 *     POST /api/flywheel/set     {"id":n,"seq":k,"tMs":t,"rpm":x,"feed":true,"hold":true}  換轉速；feed = 送一顆球，hold = 按住連射（都可以不寫）
 *     POST /api/turret/mark      {"point":0}      把砲台現在的位置記成正中間（0）或其中一端（1、2，順序不限）；
 *                                三個都記好就會算出零點與兩端極限，砲台的測試都照它轉
 *     POST /api/turret/jog       {"deltaDeg":x}   砲台慢慢轉一點點（正 = 逆時針），量兩端用
 *     GET  /api/state            目前狀態、位置、四顆角度、全部參數、上一次停止的原因
 *     GET  /api/status?id=n      跑到哪（! 這就是心跳：測試中電腦要一直問，太久沒問就自動停車）
 *                                加 &from=k 會附上第 k 筆以後的資料，網頁用它即時畫圖
 *     GET  /api/result?id=n      跑完後的完整資料（只保留最後一次）
 *     POST /api/gains            只改參數，內容見 handleGains()（沒列到的不改）；測試中不行，試開、飛輪轉著時可以
 *     POST /api/hold             {"targetDeg":x}  四顆輪子維持這個角度（最多 kMaxHoldSec 秒）
 *     POST /api/coast            {"on":true}      驅動馬達放鬆，方便用手推車；開始任何測試會自動恢復煞車
 *     POST /api/zero             把四顆輪子現在的方向存成零點（跟 Test_2_AutoSetOffset 按 A 一樣）
 *     POST /api/stop             立刻停止
 *
 * ! 車子會真的動：周圍淨空，有人拿著 Driver Station 準備按 STOP
 * ! 調好的值不會寫回 Constants，關掉 OpMode 就消失：網頁最後一頁會列出要抄哪幾行
 *
 * 檔案分區：
 *   1. 常數
 *   2. 欄位：硬體與參數
 *   3. 欄位：控制狀態（只有主迴圈改）
 *   4. 欄位：跨執行緒（HTTP ↔ 主迴圈）
 *   5. 主流程
 *   6. 控制輸出（主迴圈）
 *   7. HTTP 請求處理（HTTP 執行緒，不可碰硬體）
 *   8. 參數
 *   9. 狀態 JSON
 *  10. Telemetry
 *  11. 工具方法
 */
@TeleOp(name = SwerveTuner.kOpModeName, group = "Swerve")
public class SwerveTuner extends LinearOpMode {

    // =====================================================================
    // 1. 常數（全部鎖死，不調）
    // =====================================================================

    static final String kOpModeName = "Swerve_Tuner";
    public static final int kHttpPort = 8099;                 // Control Hub 自己的網頁用 8080，避開

    // 1-0 調參網頁：樣式、程式、教學全部在這一個檔案裡（TeamCode/src/main/assets 底下）
    private static final String kPageFile = "swerve_tuner/index.html";

    // 1-1 週期
    private static final double kSnapshotSec = 0.04;          // 單位 s：給 HTTP 看的狀態多久更新一次
    private static final double kTelemetrySec = 0.25;         // 單位 s：Driver Station 多久更新一次
    private static final int kMaxLiveRows = 400;              // 一次最多附幾筆即時資料

    // 1-2 增益上限：防止打錯一個字就變成全功率來回甩
    private static final double kMaxGainP = 3.0;              // 單位 power / rad
    private static final double kMaxGainD = 0.3;              // 單位 power / (rad/s)
    private static final double kMaxGainF = 0.9;              // 單位 power
    static final double kMaxHeadingP = 10.0;                  // 單位 (rad/s) / rad
    private static final double kMaxKsPower = 0.3;            // 單位 power
    private static final double kMinKvPowerPerMps = 0.2;      // 單位 power / (m/s)
    private static final double kMaxKvPowerPerMps = 2.0;      // 單位 power / (m/s)
    private static final double kMaxPodOffsetMm = 400.0;      // 單位 mm
    private static final double kMaxPedroTranslationP = 1.0;  // 單位 power / in
    private static final double kMaxPedroHeadingP = 10.0;     // 單位 power / rad
    private static final double kMaxFlywheelP = 1000.0;       // 單位見 FlywheelConstants 3-1
    private static final double kMaxFlywheelF = 60.0;         // 同上
    private static final double kMaxTurretP = 10.0;           // 單位 power / rad
    private static final double kMaxTurretD = 1.0;            // 單位 power / (rad/s)
    private static final double kMaxTurretF = 0.6;            // 單位 power
    private static final double kMaxTurretV = 1.0;            // 單位 power / (rad/s)

    // 1-3 斷線保護：測試中超過這麼久沒收到心跳（/api/status）就停
    // * 不能更短：Wi-Fi 掉一個封包，重新連線就要 1 秒
    private static final double kClientLostSec = 2.0;         // 單位 s：只有輪子在轉
    private static final double kClientLostDrivingSec = 1.5;  // 單位 s：整台車會動
    private static final double kMaxHoldSec = 10.0;           // 單位 s：維持角度最久多久

    // =====================================================================
    // 2. 欄位：硬體與參數（測試類別也會用）
    // =====================================================================

    SwerveSubsystem swerve;
    final SwerveModule[] modules = new SwerveModule[4];       // 順序 FL, FR, BL, BR（底盤建立的同一組）
    final String[] podNames = new String[4];
    final JoystickDrive drive = new JoystickDrive();
    AutoGains autoGains = AutoGains.defaults();
    final PedroConstants.Gains pedro = new PedroConstants.Gains();   // 單位見 PedroConstants 3-1（kS 用上面的 ksPower）
    private double ksPower = DriveConstants.kDriveKsPower;                     // 單位 power
    private double kvPowerPerMps = DriveConstants.kDriveKvPowerPerMps;         // 單位 power / (m/s)
    private double xPodOffsetMm = GyroConstants.kPinpointXPodOffsetMm;         // 單位 mm
    private double yPodOffsetMm = GyroConstants.kPinpointYPodOffsetMm;         // 單位 mm
    private double servoFullSpeedPower = ModuleConstants.kServoFullSpeedPower; // 單位 power
    MechanismTests.Rig rig;                                    // 飛輪、砲台與它們的參數
    private List<LynxModule> hubs;

    // =====================================================================
    // 3. 欄位：控制狀態（只有主迴圈改）
    // =====================================================================

    double loopSec = 0.0;                    // 單位 s：這一圈花多久
    private volatile TunerTest active = null;   // 正在跑的測試（HTTP 執行緒也會讀）
    private volatile String othersText = "";    // 目前參數的 JSON：改了才重組，不要每次更新狀態都組字串
    private boolean holding = false;         // true = 正在維持角度（/api/hold）
    private boolean coasting = false;        // true = 驅動馬達放鬆（/api/coast）
    private double holdTargetRad = 0.0;      // 單位 rad：/api/hold 的目標
    private long holdStartNanos;
    private long lastLoopNanos, lastSnapshotNanos, lastTelemetryNanos;
    private double loopHz = 0.0;             // 迴圈頻率（平滑後）

    // =====================================================================
    // 4. 欄位：跨執行緒（HTTP ↔ 主迴圈）
    // =====================================================================

    private final ConcurrentLinkedQueue<Runnable> commands = new ConcurrentLinkedQueue<>();
    // * busy 在 HTTP 執行緒就先佔住，兩台電腦同時送測試時只有一個會成功
    private final AtomicBoolean busy = new AtomicBoolean(false);
    private final AtomicInteger stopCount = new AtomicInteger();   // 收到幾次 STOP（begin() 用）
    final String session = Long.toHexString(System.currentTimeMillis());   // 每次啟動 OpMode 都不同
    private int lastId = 0;                             // 最後一次測試的編號（只有佔到 busy 的執行緒會改）
    private volatile TunerTest running = null;          // 已接受、還沒跑完的測試
    private volatile TunerTest finished = null;         // 最後一次跑完的測試
    private volatile long heartbeatNanos;               // 上一次收到心跳
    private volatile double progress = 0.0;             // 測試進度，範圍 0 ~ 1
    private volatile String message = "";               // 上一次停止的原因
    private volatile boolean started = false;           // 已按 START 才允許出力
    private volatile Snapshot snapshot = null;
    private volatile String serverError = null;

    // =====================================================================
    // 5. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        // 5-1 底盤、校正 IMU（跟 Swerve_PoseAuto 一樣）；參數的初始值 = Constants
        swerve = new SwerveSubsystem(hardwareMap);
        for (int i = 0; i < 4; i++) {
            modules[i] = swerve.getModule(i);
            podNames[i] = modules[i].getName();
        }
        if (!swerve.recalibrateImu()) message = "IMU 校正失敗：車子放穩不要動，重新按 INIT";

        // 5-1-1 飛輪、砲台：沒有裝也可以，網頁會跳過那一章
        rig = new MechanismTests.Rig(hardwareMap, isSimulated());

        // 5-2 Bulk read 改手動：每圈清一次快取，同一圈讀到的都是同一份資料
        // ! 要放在 SwerveSubsystem 之後，它的建構子會設成 AUTO
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        // 5-3 HTTP 伺服器；先確認網頁有一起搬過來（少了會在 Driver Station 顯示）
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

        // 5-4 INIT 只能看狀態、改參數；START 之後才會出力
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

    /** 每一圈最前面呼叫；實車什麼都不做，電腦練習模式（DesktopSim）用它推進模擬時間 */
    protected void beforeLoop() {
    }

    /** true = 電腦練習模式：網頁會提醒量到的數字不能抄回 Constants */
    protected boolean isSimulated() {
        return false;
    }

    /** 網頁開在哪個 port；電腦練習模式會換掉，8099 讓給啟動中心（DesktopSim 的 Hub） */
    protected int httpPort() {
        return kHttpPort;
    }

    /** 每一圈：讀感測器 → 執行電腦的命令 → 輸出 → 更新狀態 */
    private void runLoop() {
        beforeLoop();
        updateLoopTime();
        for (LynxModule hub : hubs) hub.clearBulkCache();
        // * 跟 TeleOp 一樣每圈完整讀取（含 Pinpoint），迴圈時間才會跟比賽時相同，調出來的 kD 才準
        swerve.periodic();
        rig.trackTurret();

        TunerTest before = active;
        Runnable command;
        while ((command = commands.poll()) != null) command.run();
        // * 剛開始測試的那一圈先不輸出：準備工作（例如第一次載入 Pedro）可能很久，
        // * 用太舊的感測值會誤判成「讀不到 Pinpoint」；下一圈重新讀過再開始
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
        } else if (holding && secondsSince(holdStartNanos) < kMaxHoldSec) {
            for (SwerveModule module : modules) module.runTurnOnly(holdTargetRad);
        } else {
            if (holding) message = "維持角度滿 " + (int) kMaxHoldSec + " 秒，已放鬆";
            holding = false;
            swerve.stopModules();
        }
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
            // * 自寫自動 的路線時間到了還沒跑完，就當作故障；其他測試時間到是正常結束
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
        holding = false;
        setCoast(false);
        message = "";
        progress = 0.0;
        swerve.setVoltageCompensation(DriveConstants.kTeleOpVoltageCompensation);   // 路線測試會自己打開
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

    /** 結束測試：先停車，再把資料交給 HTTP 執行緒（JSON 在那邊組，不佔主迴圈） */
    private void finish(TunerTest test, String fault) {
        test.end();
        swerve.stopModules();
        setCoast(false);   // * Pedro 的測試會把驅動馬達改成放鬆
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
        if (active != null) finish(active, "收到 STOP");
        holding = false;
        setCoast(false);
        swerve.stopModules();
    }

    private void setCoast(boolean on) {
        coasting = on;
        for (SwerveModule module : modules) {
            module.setZeroPowerBehavior(on ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /** 四顆輪子都要先擺正朝前：現在的方向存成零點，寫進 Control Hub，重開機也在 */
    private void saveZeros() {
        holding = false;
        swerve.stopModules();
        message = "";
        for (SwerveModule module : modules) {
            if (!module.saveCurrentAsOffset()) message = "零點存檔失敗，再按一次";
        }
    }

    // =====================================================================
    // 7. HTTP 請求處理（HTTP 執行緒，不可碰硬體）
    // =====================================================================

    private TunerHttpServer.Response handleRequest(String method, String path, Map<String, String> query,
                                                   String body) throws JSONException, IOException {
        // 7-1 只讀資料
        if (method.equals("GET")) {
            if (path.equals("/")) return TunerHttpServer.Response.file("text/html", readPage());
            switch (path) {
                case "/api/state":
                    return TunerHttpServer.Response.ok(stateJson());
                case "/api/status":
                    return handleStatus(readInt(query, "id", null), readInt(query, "from", -1));
                case "/api/result":
                    return handleResult(readInt(query, "id", null));
                default:
                    return TunerHttpServer.Response.error(404, "沒有這個網址（GET）：" + path);
            }
        }

        // 7-2 STOP：不看內容、不看狀態，一律接受
        if (path.equals("/api/stop")) {
            stopCount.incrementAndGet();
            commands.add(this::stopEverything);   // 主迴圈下一圈就會執行
            // * 附上次數：網頁馬上知道，接著按的動作才不會被當成 STOP 之前送的
            return TunerHttpServer.Response.ok("{\"ok\":true,\"stopCount\":" + stopCount.get() + "}");
        }

        // 7-3 其他命令
        JSONObject json = new JSONObject(body.isEmpty() ? "{}" : body);
        int seenStops = json.optInt("stopCount", -1);   // 電腦送出時看到的 STOP 次數，-1 = 沒給（不檢查）
        // ! Wi-Fi 慢的時候，STOP 之前送的動作可能比 STOP 還晚到：不可以執行，也要讓網頁知道
        if (isStale(seenStops)) return TunerHttpServer.Response.error(409, "剛按過 STOP，再按一次");
        switch (path) {
            case "/api/ramp":
                return launch(new TurnTests.Ramp(this, json));
            case "/api/trial":
                return launch(new TurnTests.Pid(this, json));
            case "/api/spin":
                return launch(new TurnTests.Spin(this, json));
            case "/api/breakaway":
                return launch(new DriveTests.Breakaway(this, json));
            case "/api/drive":
                return launch(new DriveTests.Straight(this, json));
            case "/api/heading":
                return launch(new DriveTests.Heading(this, json));
            case "/api/offsets":
                return launch(new DriveTests.PodOffsets(this, json));
            case "/api/pedro/hold":
                return launch(new PedroTests.Hold(this, json));
            case "/api/pedro/run":
                return launch(new PedroTests.Run(this, json));
            case "/api/pedro/dash":
                return launch(new PedroTests.Dash(this, json));
            case "/api/pedro/brake":
                return launch(new PedroTests.Brake(this, json));
            case "/api/flywheel/power":
                return launch(new MechanismTests.FlywheelPower(this, json));
            case "/api/flywheel/speed":
                return launch(new MechanismTests.FlywheelSpeed(this, json));
            case "/api/flywheel/live":
                return launch(new MechanismTests.FlywheelLive(this, json));
            case "/api/flywheel/set":
                return handleFlywheelSet(json);
            case "/api/turret/mark":
                return handleTurretMark(json);
            case "/api/turret/jog":
                return launch(new MechanismTests.TurretJog(this, json));
            case "/api/turret/power":
                return launch(new MechanismTests.TurretPower(this, json));
            case "/api/turret/pid":
                return launch(new MechanismTests.TurretPid(this, json));
            case "/api/turret/track":
                return launch(new MechanismTests.TurretTrack(this, json));
            case "/api/live":
                return launch(new DriveTests.Live(this, json));
            case "/api/stick":
                return handleStick(json);
            case "/api/run":
                return launch(new RouteTest(this, json));
            case "/api/gains":
                return handleGains(json);
            case "/api/hold":
                return handleHold(json, seenStops);
            case "/api/coast":
                boolean on = json.optBoolean("on", true);
                return runWhenIdle(() -> {
                    if (on && isStale(seenStops)) return;
                    holding = false;
                    setCoast(on);
                });
            case "/api/zero":
                return runWhenIdle(this::saveZeros);
            default:
                return TunerHttpServer.Response.error(404, "沒有這個網址（POST）：" + path);
        }
    }

    /** 7-4 開始一個測試：檢查能不能跑 → 佔位 → 交給主迴圈 */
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

    /**
     * 7-5 測試跑到哪；同時就是心跳
     * * 只有「問正在跑的這個測試」才算心跳：別的網頁一直在讀 /api/state，
     * * 如果那也算，下指令的網頁當掉時機器就不會停
     *
     * @param from 從第幾筆資料開始附上（-1 = 不要資料）
     */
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

    /** 網頁的搖桿：直接交給正在跑的 Live（不排隊，下一圈就用到）；同時就是心跳 */
    private TunerHttpServer.Response handleStick(JSONObject json) {
        TunerTest now = running;
        boolean withFlywheel = now instanceof MechanismTests.FlywheelLive;
        if (!(now instanceof DriveTests.Live || withFlywheel) || now.id != json.optInt("id", 0)) {
            return TunerHttpServer.Response.error(404, "遙控已經結束，放開搖桿再推一次");
        }
        // * 飛輪沒有 Pinpoint 也能測，所以開底盤時才檢查
        Snapshot state = snapshot;
        if (withFlywheel && (state == null || state.poseLost || !state.pinpointStatus.equals("READY"))) {
            return TunerHttpServer.Response.error(409, "Pinpoint 還沒準備好，底盤不能開");
        }
        (withFlywheel ? ((MechanismTests.FlywheelLive) now).chassis : (DriveTests.Live) now).setStick(json);
        heartbeatNanos = SwerveModule.nanoClock.getAsLong();
        return TunerHttpServer.Response.ok(stateJson());
    }

    /** 網頁的飛輪拉桿：跟搖桿一樣直接交給正在跑的 FlywheelLive，不排隊；心跳另外由 /api/status 負責 */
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

    /**
     * 只改參數，全部都可以不寫（不寫 = 不改）；單位見 Constants
     *   {"FL":{"kP":..,"kD":..,"kF":..}, "FR":..., "servoFullSpeedPower":..,
     *    "ksPower":.., "kvPowerPerMps":.., "headingKP":.., "xPodOffsetMm":.., "yPodOffsetMm":..,
     *    "auto":{"maxAccelMps2":..}, "pedroTranslationP":.., "pedroHeadingP":..,
     *    "pedroMaxSpeedInPerSec":.., "pedroNaturalDecelInPerSec2":.., "pedroBrakeDelaySec":.., "pedroBrakeDecelInPerSec2":..,
     *    "pedroTurnBrakeDelaySec":.., "pedroTurnBrakeDecelRadPerSec2":..,
     *    "flywheelP":.., "flywheelF":.., "turretP":.., "turretD":.., "turretF":.., "turretV":..,
     *    "turretOffsetDeg":.., "turretMinDeg":.., "turretMaxDeg":..,
     *    "driveReversed":{"FL":true, ...}}   驅動馬達反轉；任何測試（含試開）進行中都不能改
     */
    private TunerHttpServer.Response handleGains(JSONObject json) throws JSONException {
        // * 先全部檢查完再交給主迴圈：有一個寫錯就整份都不套用
        PidfGains[] turnGains = parseTurnGains(json);
        Double servoFull = optRange(json, "servoFullSpeedPower", 0.02, 1.0);
        Double ks = optRange(json, "ksPower", 0.0, kMaxKsPower);
        Double kv = optRange(json, "kvPowerPerMps", kMinKvPowerPerMps, kMaxKvPowerPerMps);
        Double headingKp = optRange(json, "headingKP", 0.0, kMaxHeadingP);
        Double xOffset = optRange(json, "xPodOffsetMm", -kMaxPodOffsetMm, kMaxPodOffsetMm);
        Double yOffset = optRange(json, "yPodOffsetMm", -kMaxPodOffsetMm, kMaxPodOffsetMm);
        Double translationP = optRange(json, "pedroTranslationP", 0.0, kMaxPedroTranslationP);
        Double headingP = optRange(json, "pedroHeadingP", 0.0, kMaxPedroHeadingP);
        // * 車子量出來是多少就用多少：範圍很寬，只擋打錯的數字與會除以 0 的值
        Double pedroMaxSpeed = optRange(json, "pedroMaxSpeedInPerSec", 5.0, 300.0);
        Double pedroNaturalDecel = optRange(json, "pedroNaturalDecelInPerSec2", 5.0, 1000.0);
        Double pedroBrakeDelay = optRange(json, "pedroBrakeDelaySec", 0.0, 1.0);
        Double pedroBrakeDecel = optRange(json, "pedroBrakeDecelInPerSec2", 5.0, 1000.0);
        Double pedroTurnBrakeDelay = optRange(json, "pedroTurnBrakeDelaySec", 0.0, 1.0);
        Double pedroTurnBrakeDecel = optRange(json, "pedroTurnBrakeDecelRadPerSec2", 1.0, 1000.0);
        Double flywheelP = optRange(json, "flywheelP", 0.0, kMaxFlywheelP);
        Double flywheelF = optRange(json, "flywheelF", 0.0, kMaxFlywheelF);
        Double turretP = optRange(json, "turretP", 0.0, kMaxTurretP);
        Double turretD = optRange(json, "turretD", 0.0, kMaxTurretD);
        Double turretF = optRange(json, "turretF", 0.0, kMaxTurretF);
        Double turretV = optRange(json, "turretV", 0.0, kMaxTurretV);
        Double turretOffsetDeg = optRange(json, "turretOffsetDeg", 0.0, 360.0);
        Double turretMinDeg = optRange(json, "turretMinDeg", -360.0, 0.0);
        Double turretMaxDeg = optRange(json, "turretMaxDeg", 0.0, 360.0);
        if (turretMinDeg != null || turretMaxDeg != null) {
            double min = turretMinDeg != null ? turretMinDeg : rig.turretMinDeg, max = turretMaxDeg != null ? turretMaxDeg : rig.turretMaxDeg;
            String problem = max - min == 360.0 ? "" : MechanismTests.Rig.rangeProblem(min, max);   // 360 = 沒有極限
            if (!problem.isEmpty()) return TunerHttpServer.Response.error(400, "砲台：" + problem);
        }
        JSONObject reversedJson = json.optJSONObject("driveReversed");
        Boolean[] reversed = new Boolean[4];   // null = 不改
        for (int i = 0; i < 4; i++) {
            if (reversedJson == null || !reversedJson.has(podNames[i])) continue;
            reversed[i] = reversedJson.getBoolean(podNames[i]);
            if (busy.get() && reversed[i] != modules[i].isDriveReversed()) {
                return TunerHttpServer.Response.error(409, "輪子在動，不能反轉馬達：先按 STOP");
            }
        }
        JSONObject auto = json.optJSONObject("auto");
        RouteTest.applyGains(AutoGains.defaults(), auto);
        if (busy.get() && !isLive(running)) return TunerHttpServer.Response.error(409, "測試進行中，不能改參數");
        commands.add(() -> {
            if (active != null && !isLive(active)) return;   // 剛好有測試搶先開始：不要跑到一半換參數
            applyTurnGains(turnGains);
            for (int i = 0; i < 4; i++) {
                if (active == null && reversed[i] != null && reversed[i] != modules[i].isDriveReversed()) {
                    modules[i].setDriveReversed(reversed[i]);
                }
            }
            if (servoFull != null) {
                servoFullSpeedPower = servoFull;
                for (SwerveModule module : modules) module.setServoFullSpeedPower(servoFull);
            }
            if (ks != null) ksPower = ks;
            if (kv != null) kvPowerPerMps = kv;
            if (ks != null || kv != null) swerve.setDriveFeedforward(ksPower, kvPowerPerMps);
            if (headingKp != null) drive.headingHoldKp = headingKp;
            if (xOffset != null) xPodOffsetMm = xOffset;
            if (yOffset != null) yPodOffsetMm = yOffset;
            if (xOffset != null || yOffset != null) restorePodOffsets();
            if (translationP != null) pedro.translationP = translationP;
            if (headingP != null) pedro.headingP = headingP;
            if (pedroMaxSpeed != null) pedro.maxSpeedInPerSec = pedroMaxSpeed;
            if (pedroNaturalDecel != null) pedro.naturalDecelInPerSec2 = pedroNaturalDecel;
            if (pedroBrakeDelay != null) pedro.brakeDelaySec = pedroBrakeDelay;
            if (pedroBrakeDecel != null) pedro.brakeDecelInPerSec2 = pedroBrakeDecel;
            if (pedroTurnBrakeDelay != null) pedro.turnBrakeDelaySec = pedroTurnBrakeDelay;
            if (pedroTurnBrakeDecel != null) pedro.turnBrakeDecelRadPerSec2 = pedroTurnBrakeDecel;
            if (flywheelP != null) rig.flywheelP = flywheelP;
            if (flywheelF != null) rig.flywheelF = flywheelF;
            if (turretP != null) rig.turretP = turretP;
            if (turretD != null) rig.turretD = turretD;
            if (turretF != null) rig.turretF = turretF;
            if (turretV != null) rig.turretV = turretV;
            if (turretOffsetDeg != null) rig.turretOffsetDeg = turretOffsetDeg;
            if (turretMinDeg != null) rig.turretMinDeg = turretMinDeg;
            if (turretMaxDeg != null) rig.turretMaxDeg = turretMaxDeg;
            rig.applyGains();
            RouteTest.applyGains(autoGains, auto);
            refreshOthersText();
        });
        return TunerHttpServer.Response.ok("{\"ok\":true}");
    }

    /** 人自己在開車、轉飛輪，沒有在量東西：邊開邊換參數才感覺得出差別 */
    private static boolean isLive(TunerTest test) {
        return test instanceof DriveTests.Live || test instanceof MechanismTests.FlywheelLive;
    }

    private TunerHttpServer.Response handleHold(JSONObject json, int seenStops) {
        double rad = Math.toRadians(TunerTest.readRange(json, "targetDeg", -180.0, 180.0, null));
        return runWhenIdle(() -> {
            if (isStale(seenStops)) return;   // 排隊的時候剛好收到 STOP
            setCoast(false);
            holdTargetRad = rad;
            holdStartNanos = SwerveModule.nanoClock.getAsLong();
            holding = true;
        });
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

    /** true = 電腦送出這個動作之後又收到過 STOP；seenStops = -1 代表電腦沒給 */
    private boolean isStale(int seenStops) {
        return seenStops >= 0 && seenStops != stopCount.get();
    }

    /** 7-6 沒有測試在跑時才執行的命令 */
    private TunerHttpServer.Response runWhenIdle(Runnable command) {
        if (!started) return TunerHttpServer.Response.error(409, "還沒按 START（Driver Station）");
        if (busy.get()) return TunerHttpServer.Response.error(409, "測試進行中");
        commands.add(() -> {
            if (active == null) command.run();   // 剛好有測試搶先開始：讓測試跑完
        });
        return TunerHttpServer.Response.ok("{\"ok\":true}");
    }

    /** 7-7 調參網頁（放在 assets，跟程式一起安裝到 Control Hub） */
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

    /** 把里程計位置設成目前的參數（PodOffsets 測試會暫時改成 0） */
    void restorePodOffsets() {
        swerve.setPodOffsetsMm(xPodOffsetMm, yPodOffsetMm);
    }

    double getKsPower() {
        return ksPower;
    }

    /** {"FL":{"kP":..,"kD":..,"kF":..}, ...} → 陣列；沒列到的 pod 是 null（不改），列到的三個值都要給 */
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
                : holding ? "HOLD" : coasting ? "COAST" : "IDLE";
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
        final double flywheelRpm = rig.flywheel != null ? rig.flywheel.getCurrentRpm() : 0.0;
        final double turretDeg = rig.turret != null ? rig.turret.getAngleDeg() : 0.0;
        final double turretRawDeg = rig.turret != null ? rig.turret.getRawDeg() : 0.0;
        final double turretVolts = rig.turret != null ? rig.turret.getEncoderVolts() : 0.0;
        final PidfGains[] gains = new PidfGains[4];
        // 其他參數
        final String others = othersText;

        Snapshot() {
            for (int i = 0; i < 4; i++) {
                angleRad[i] = modules[i].getAngleRad();
                power[i] = modules[i].getLastTurnPower();
                drivePower[i] = modules[i].getLastDrivePower();
                offsetSaved[i] = modules[i].isOffsetSaved();
                gains[i] = modules[i].getTurnPidf();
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
                "{\"ok\":true,\"opmode\":\"%s\",\"session\":\"%s\",\"simulated\":%b,\"mode\":\"%s\",\"started\":%b,"
                        + "\"message\":%s,\"stopCount\":%d,\"runningId\":%d,\"progress\":%.3f,"
                        + "\"loopHz\":%.1f,\"loopMs\":%.1f,\"voltage\":%.2f,\"pinpoint\":\"%s\",\"speedMps\":%.3f,"
                        + "\"headingDeg\":%.2f,\"pose\":{\"xIn\":%.3f,\"yIn\":%.3f,\"headingDeg\":%.2f},",
                kOpModeName, session, isSimulated(), mode, started, TunerHttpServer.quote(message), stopCount.get(),
                test == null ? 0 : test.id, progress, now.hz, now.hz > 0.0 ? 1000.0 / now.hz : 0.0, now.volts,
                now.pinpointStatus, now.speedMps, Math.toDegrees(now.pose.getHeading()),
                DistanceUnit.METER.toInches(now.pose.getX()), DistanceUnit.METER.toInches(now.pose.getY()),
                Math.toDegrees(now.pose.getHeading())));
        // 9-2 目前的參數與 Constants 裡的參數（網頁拿來比較哪些還沒抄回去）
        sb.append(now.others).append(String.format(Locale.US,
                ",\"hubHeading\":%b,\"hasFlywheel\":%b,\"flywheelRpm\":%.0f,\"hasTurret\":%b,\"turretDeg\":%.1f,"
                        + "\"turretRawDeg\":%.1f,\"turretVolts\":%.3f",
                now.hubHeading, rig.flywheel != null, now.flywheelRpm, rig.turret != null, now.turretDeg, now.turretRawDeg, now.turretVolts));
        sb.append(",\"constants\":").append(kConstantsJson).append(",\"pods\":[");
        // 9-3 四顆輪子（power = 轉向伺服；drivePower = 驅動馬達，正 = 往輪子的前端滾，網頁用它畫箭頭）
        for (int i = 0; i < 4; i++) {
            sb.append(i == 0 ? "" : ",").append(String.format(Locale.US,
                    "{\"name\":\"%s\",\"angleDeg\":%.2f,\"power\":%.3f,\"drivePower\":%.3f,\"offsetSaved\":%b,%s}",
                    podNames[i], Math.toDegrees(now.angleRad[i]), now.power[i], now.drivePower[i], now.offsetSaved[i],
                    gainsFields(now.gains[i])));
        }
        return sb.append("]}").toString();
    }

    /** Constants 裡寫的值（目前安裝在機器上的版本） */
    private static final String kConstantsJson = buildConstantsJson();

    private static String buildConstantsJson() {
        StringBuilder sb = new StringBuilder("{").append(othersJson(OIConstants.kHeadingHoldP,
                DriveConstants.kDriveKsPower, DriveConstants.kDriveKvPowerPerMps, ModuleConstants.kServoFullSpeedPower,
                GyroConstants.kPinpointXPodOffsetMm, GyroConstants.kPinpointYPodOffsetMm,
                new PedroConstants.Gains(), AutoGains.defaults())).append(',').append(MechanismTests.Rig.constantsText());
        boolean[] reversed = new boolean[4];
        for (int i = 0; i < 4; i++) reversed[i] = DriveConstants.kAllPods[i].driveMotorReversed;
        sb.append(',').append(reversedText(reversed));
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

    /** 四顆轉向增益以外的參數；「目前的」和「Constants 裡的」用同一份格式，網頁才能一個一個比 */
    private static String othersJson(double headingKp, double ks, double kv, double servoFull, double xOffsetMm,
                                     double yOffsetMm, PedroConstants.Gains pedro, AutoGains auto) {
        return String.format(Locale.US, "\"headingKP\":%.3f,\"ksPower\":%.4f,\"kvPowerPerMps\":%.4f,"
                        + "\"servoFullSpeedPower\":%.3f,\"xPodOffsetMm\":%.2f,\"yPodOffsetMm\":%.2f,"
                        + "\"pedroTranslationP\":%.3f,\"pedroHeadingP\":%.3f,\"pedroMaxSpeedInPerSec\":%.1f,"
                        + "\"pedroNaturalDecelInPerSec2\":%.1f,\"pedroBrakeDelaySec\":%.3f,\"pedroBrakeDecelInPerSec2\":%.1f,"
                        + "\"pedroTurnBrakeDelaySec\":%.3f,\"pedroTurnBrakeDecelRadPerSec2\":%.1f,\"auto\":%s",
                headingKp, ks, kv, servoFull, xOffsetMm, yOffsetMm, pedro.translationP, pedro.headingP,
                pedro.maxSpeedInPerSec, pedro.naturalDecelInPerSec2, pedro.brakeDelaySec, pedro.brakeDecelInPerSec2,
                pedro.turnBrakeDelaySec, pedro.turnBrakeDecelRadPerSec2,
                RouteTest.gainsText(auto));
    }

    /** 參數改了就呼叫（只在主迴圈） */
    private void refreshOthersText() {
        boolean[] reversed = new boolean[4];
        for (int i = 0; i < 4; i++) reversed[i] = modules[i].isDriveReversed();
        othersText = othersJson(drive.headingHoldKp, ksPower, kvPowerPerMps, servoFullSpeedPower,
                xPodOffsetMm, yPodOffsetMm, pedro, autoGains)
                + "," + rig.gainsText() + "," + rig.marksText() + "," + reversedText(reversed);
    }

    /** 四顆驅動馬達的方向："driveReversed":{"FL":true,...} */
    private static String reversedText(boolean[] reversed) {
        StringBuilder sb = new StringBuilder("\"driveReversed\":{");
        for (int i = 0; i < 4; i++) {
            sb.append(i == 0 ? "\"" : ",\"").append(DriveConstants.kAllPods[i].podName).append("\":").append(reversed[i]);
        }
        return sb.append('}').toString();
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
        else if (holding) status = String.format(Locale.US, "維持在 %.0f°", Math.toDegrees(holdTargetRad));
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

    /** 網址上的整數參數；fallback = null 代表一定要給 */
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
