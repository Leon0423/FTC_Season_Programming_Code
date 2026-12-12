package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.auto.AutoGains;
import org.firstinspires.ftc.teamcode.Swerve.auto.FieldSpeeds;
import org.firstinspires.ftc.teamcode.Swerve.auto.PathBuilder;
import org.firstinspires.ftc.teamcode.Swerve.auto.PathSegment;
import org.firstinspires.ftc.teamcode.Swerve.auto.PinpointWatchdog;
import org.firstinspires.ftc.teamcode.Swerve.auto.SegmentRunner;
import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * 自寫 Auto 實車即時調參（計畫 1-7，電腦透過 HTTP 控制）
 *
 *   跟 Swerve_PoseAuto 用同一套 SegmentRunner / DriveToPoseCommand / FollowCurveCommand，
 *   差別是：路徑由電腦送過來、調參值可以在兩次測試之間即時改、每段跑完回報誤差與速度統計。
 *
 *   用法：
 *     1. Driver Station 選這個 OpMode → INIT → START（START 前不會出力）
 *     2. 電腦連上 Control Hub Wi-Fi，用 tools/auto_tuner/auto_tuner.py 或 curl 操作
 *        網址 http://192.168.43.1:8099（跟 PidfLiveTuner 同一個 port，兩個不會同時跑）
 *     3. 改 gains → run → 看 result → 再改 gains → 再 run（建議 returnToStart = true，每次從同一點出發）
 *     4. 調好的值不會自動寫回 Constants，要手動抄到 AutoConstants（telemetry / API 會列出）
 *
 *   路徑座標：以「按下 run 那一刻的車子位置與車頭」為原點的車子座標
 *     dxIn = 往前（in）、dyIn = 往左（in）、dHeadingDeg = 相對起始車頭的角度（deg，逆時針為正）
 *     每段的位置 / 角度都是相對「起點」，不是相對上一段
 *
 *   HTTP API：
 *     GET  /api/state                目前模式、Pinpoint、位置、調參值、執行中這段的即時誤差
 *     GET  /api/gains                目前調參值
 *     POST /api/gains                {"kPTranslation":6, "kPTheta":3, "maxAccelMps2":1, "maxDecelMps2":0.8,
 *                                     "kPCrossTrack":3, "maxLateralAccelMps2":1}（沒給的不改）或 {"reset":true}
 *     POST /api/run                  {"segments":[{"type":"line","dxIn":24,"dyIn":0,"dHeadingDeg":0,"speedMps":0.6},
 *                                     {"type":"curve","controlsIn":[[24,24]],"dxIn":0,"dyIn":48,"dHeadingDeg":90,
 *                                      "speedMps":0.5}], "returnToStart":true}  → {"runId":n}
 *     GET  /api/run/result?id=n      跑完後每段的統計
 *     POST /api/stop                 立刻停車、中止這次測試
 *
 * ! 車子會真的開動：測試範圍內不要有人和線，手放在 Driver Station 的 STOP 上
 * ! 執行中不能改調參值（409），要等這次跑完或先 stop：曲線速度表在 run 時就算好，改一半會前後不一致
 * ! 每段有安全逾時 kMaxSegmentSec（只有調參工具有，正式 Auto 不做逾時）
 *
 * 檔案分區：
 *   1. 常數
 *   2. 欄位：底盤與調參值
 *   3. 欄位：執行狀態（只有主迴圈改）
 *   4. 欄位：跨執行緒（HTTP ↔ 主迴圈）
 *   5. 主流程 runOpMode
 *   6. 執行測試路徑
 *   7. HTTP 請求處理（HTTP 執行緒）
 *   8. 狀態 JSON / Telemetry
 *   9. 工具方法
 *  10. 內部類別：Mode、SegmentSpec、SegmentStats
 */
@TeleOp(name = "Swerve_Auto_LiveTuner", group = "Swerve")
public class AutoLiveTuner extends LinearOpMode {

    // =====================================================================
    // 1. 常數
    // =====================================================================

    private static final int kHttpPort = PidfLiveTuner.kHttpPort;   // 跟 PidfLiveTuner 共用 8099
    private static final double kStateIntervalSec = 0.05;           // 單位 s：狀態 JSON 更新週期
    private static final double kTelemetryIntervalSec = 0.25;       // 單位 s：Driver Station 更新週期
    private static final double kPauseBetweenSegmentsSec = 0.3;     // 單位 s：段與段之間停多久（假動作）
    private static final double kMaxSegmentSec = 15.0;              // 單位 s：單段安全逾時（只有調參工具有）
    private static final double kReturnSpeedMps = 0.4;              // 單位 m/s：returnToStart 回程速度

    // 1-1 測試路徑防呆
    private static final int kMaxSegments = 10;
    private static final double kMaxOffsetInches = 72.0;            // 單位 in：離起點最遠多少
    private static final double kMaxHeadingOffsetDeg = 180.0;       // 單位 deg：相對起始車頭最多轉多少
    // ! 超過 180° 的目標會走最短邊（HeadingController 只展開一次），所以限制在 ±180°

    // 1-2 調參值防呆（{最小, 最大}）
    private static final double[] kRangeKP = {0.0, 30.0};           // kPTranslation / kPTheta / kPCrossTrack
    private static final double[] kRangeAccelMps2 = {0.1, 5.0};     // 加速度 / 減速度 / 側向加速度，單位 m/s²
    private static final double[] kRangeFThetaRadPerSec = {0.0, 1.0}; // 朝向 F 項，單位 rad/s
    private static final double[] kRangeEndTimeoutSec = {0.1, 3.0};   // 尾端逾時，單位 s

    // =====================================================================
    // 2. 欄位：底盤與調參值
    // =====================================================================

    private SwerveSubsystem swerve;
    // * 唯一一份 AutoGains：所有 Command 都讀它，只在主迴圈改
    private final AutoGains gains = AutoGains.defaults();

    // =====================================================================
    // 3. 欄位：執行狀態（只有主迴圈改）
    // =====================================================================

    private Mode mode = Mode.IDLE;
    private final List<SegmentRunner> runners = new ArrayList<>();
    private final List<SegmentStats> stats = new ArrayList<>();
    private int runId = 0;
    private int segmentIndex = 0;
    private boolean pausing = false;                       // true = 這段到點了，正在段間停頓
    private final PinpointWatchdog watchdog = new PinpointWatchdog(AutoConstants.kPinpointFaultSamples);
    private final ElapsedTime segmentTimer = new ElapsedTime();
    private final ElapsedTime pauseTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();
    private Pose2d lastPose = null;                        // 上一圈位置（算實際速度）
    private double loopHz = 0.0;                           // 迴圈頻率（指數平滑）
    private double lastLoopRuntimeSec = 0.0;               // 單位 s：上一圈的 getRuntime()
    private String lastMessage = "";                       // 最近一次錯誤 / 中止原因

    // =====================================================================
    // 4. 欄位：跨執行緒（HTTP ↔ 主迴圈）
    // =====================================================================

    private final ConcurrentLinkedQueue<Runnable> commands = new ConcurrentLinkedQueue<>();
    private final AtomicInteger runIdGenerator = new AtomicInteger(0);
    private volatile boolean started = false;              // 已按 START 才允許出力
    private volatile Mode publicMode = Mode.IDLE;          // 給 HTTP 執行緒看的模式
    private volatile String stateJson = "{\"ok\":true,\"mode\":\"BOOT\"}";
    private volatile String gainsJson = "{}";
    private volatile int lastRunId = 0;                    // 最後結束（完成或中止）的測試編號
    private volatile String lastRunJson = null;
    private volatile String serverError = null;

    // =====================================================================
    // 5. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        // 5-1 底盤（建構子會設 bulk read AUTO、陀螺儀、電壓）
        swerve = new SwerveSubsystem(hardwareMap);
        gainsJson = buildGainsJson();

        // 5-2 啟動 HTTP 伺服器
        TunerHttpServer server = new TunerHttpServer(kHttpPort, this::handleRequest);
        try {
            server.start();
        } catch (Exception e) {
            serverError = e.toString();
        }

        try {
            // 5-3 INIT：只接受改調參值，不出力
            while (opModeInInit()) {
                swerve.periodic();
                runCommands();
                swerve.stopModules();
                updateLoopHz();
                publishState(false);
                showTelemetry();
            }

            // 5-4 START 之後才允許跑測試路徑
            started = true;
            loopTimer.reset();
            while (opModeIsActive()) {
                double dtSec = loopTimer.seconds();
                loopTimer.reset();
                swerve.periodic();
                runCommands();
                if (mode == Mode.RUNNING) {
                    runStep(dtSec);
                } else {
                    swerve.stopModules();
                }
                updateLoopHz();
                publishState(false);
                showTelemetry();
            }
        } finally {
            // 5-5 結束：停車、關伺服器
            started = false;
            if (mode == Mode.RUNNING) {
                abortRun("OpMode 結束");
            }
            swerve.stopModules();
            server.stop();
        }
    }

    /** 執行 HTTP 執行緒丟過來的命令（硬體與調參值只在主迴圈改） */
    private void runCommands() {
        Runnable command;
        while ((command = commands.poll()) != null) {
            command.run();
        }
    }

    // =====================================================================
    // 6. 執行測試路徑
    // =====================================================================

    /** 依電腦送來的路徑建立所有段（在主迴圈執行，起點 = 這一刻的位置） */
    private void startRun(int id, List<SegmentSpec> specs, boolean returnToStart) {
        // 6-1 起點：這一刻的位置與車頭（m / rad → in / deg 給 PathBuilder，PathBuilder 再換回去）
        Pose2d startPose = swerve.getPose();
        double startHeadingRad = startPose.getHeading();
        double cos = Math.cos(startHeadingRad);
        double sin = Math.sin(startHeadingRad);
        double x0Inches = DistanceUnit.METER.toInches(startPose.getX());
        double y0Inches = DistanceUnit.METER.toInches(startPose.getY());
        double h0Deg = Math.toDegrees(startHeadingRad);

        // 6-2 車子座標的偏移 → 場地座標（Pedro），交給 PathBuilder 建段（曲線取樣、速度表在這裡算好）
        runners.clear();
        stats.clear();
        try {
            PathBuilder builder = new PathBuilder(x0Inches, y0Inches, h0Deg, gains);
            for (SegmentSpec spec : specs) {
                double xInches = x0Inches + spec.dxInches * cos - spec.dyInches * sin;
                double yInches = y0Inches + spec.dxInches * sin + spec.dyInches * cos;
                double headingDeg = h0Deg + spec.dHeadingDeg;
                if (spec.curve) {
                    double[][] controlsInches = new double[spec.controlsInches.length][];
                    for (int i = 0; i < controlsInches.length; i++) {
                        double cx = spec.controlsInches[i][0];
                        double cy = spec.controlsInches[i][1];
                        controlsInches[i] = new double[]{
                                x0Inches + cx * cos - cy * sin,
                                y0Inches + cx * sin + cy * cos};
                    }
                    builder.curve(controlsInches, xInches, yInches, headingDeg, spec.speedMps);
                } else {
                    builder.line(xInches, yInches, headingDeg, spec.speedMps);
                }
            }
            if (returnToStart) {
                builder.line(x0Inches, y0Inches, h0Deg, kReturnSpeedMps);
            }
            for (PathSegment segment : builder.build()) {
                runners.add(new SegmentRunner(segment, swerve, gains));
                stats.add(new SegmentStats(segment));
            }
        } catch (IllegalArgumentException e) {
            // ! 例如曲線控制點不合理：不跑，回報錯誤
            runId = id;
            finishRun(true, "路徑建立失敗：" + e.getMessage());
            return;
        }

        // 6-3 開始
        runId = id;
        segmentIndex = 0;
        pausing = false;
        watchdog.reset();
        lastPose = startPose;
        lastMessage = "";
        setMode(Mode.RUNNING);
    }

    /** RUNNING 時每圈呼叫一次 */
    private void runStep(double dtSec) {
        // 6-4 規則 C：Pinpoint 連續 N 圈不是 READY → 中止（不退回輪子 encoder）
        if (watchdog.update(swerve.isPinpointReady())) {
            abortRun("Pinpoint 掉線：狀態 = " + swerve.getPinpointStatus());
            return;
        }

        // 6-5 段間停頓：停車，時間到才換下一段
        if (pausing) {
            swerve.stopModules();
            if (pauseTimer.seconds() >= kPauseBetweenSegmentsSec) {
                pausing = false;
                segmentIndex++;
                if (segmentIndex >= runners.size()) {
                    finishRun(false, "");
                }
            }
            lastPose = swerve.getPose();
            return;
        }

        // 6-6 跑目前這段
        SegmentRunner runner = runners.get(segmentIndex);
        SegmentStats segmentStats = stats.get(segmentIndex);
        if (!runner.isStarted()) {
            runner.initialize();
            segmentTimer.reset();
            segmentStats.begin(swerve.getPose());
        }
        runner.execute();
        segmentStats.update(runner, swerve.getPose(), lastPose, dtSec, gains);
        lastPose = swerve.getPose();

        // 6-7 到點或中止
        if (runner.isFinished()) {
            boolean aborted = runner.wasAborted();
            runner.end(aborted);
            swerve.stopModules();
            if (aborted) {
                abortRun(runner.getAbortReason());
                return;
            }
            segmentStats.finish(runner, segmentTimer.seconds());
            pausing = true;
            pauseTimer.reset();
            return;
        }

        // 6-8 安全逾時
        if (segmentTimer.seconds() > kMaxSegmentSec) {
            abortRun(String.format(Locale.US, "第 %d 段超過 %.0f s 沒到點", segmentIndex + 1, kMaxSegmentSec));
        }
    }

    /** 中止：結束目前這段的 Command、停車、回報 */
    private void abortRun(String reason) {
        if (segmentIndex < runners.size()) {
            runners.get(segmentIndex).end(true);
            // * 段間停頓時中止：這段已經到點，結果保留 OK
            if (!pausing) stats.get(segmentIndex).result = "ABORTED：" + reason;
        }
        swerve.stopModules();
        finishRun(true, reason);
    }

    /** 整理結果 JSON、回到 IDLE */
    private void finishRun(boolean aborted, String reason) {
        lastMessage = reason;
        lastRunJson = buildRunJson(aborted, reason);   // 先寫資料，再更新編號，避免讀到舊資料
        lastRunId = runId;
        setMode(Mode.IDLE);
    }

    private void setMode(Mode newMode) {
        mode = newMode;
        publicMode = newMode;
    }

    // =====================================================================
    // 7. HTTP 請求處理（在 HTTP 執行緒執行，不可碰硬體、不可直接改 gains）
    // =====================================================================

    private TunerHttpServer.Response handleRequest(String method, String path,
                                                   Map<String, String> query, String body)
            throws Exception {
        switch (path) {
            case "/":
            case "/api/state":
                return TunerHttpServer.Response.ok(stateJson);

            case "/api/gains":
                if (method.equals("GET")) return TunerHttpServer.Response.ok(gainsJson);
                return handleGains(method, body);

            case "/api/run":
                return handleRun(method, body);

            case "/api/run/result":
                return handleRunResult(query);

            case "/api/stop":
                if (!method.equals("POST")) return TunerHttpServer.Response.error(400, "use POST");
                commands.add(() -> {
                    if (mode == Mode.RUNNING) abortRun("電腦送出 stop");
                    swerve.stopModules();
                });
                return TunerHttpServer.Response.ok("{\"ok\":true}");

            default:
                return TunerHttpServer.Response.error(404, "unknown path " + path);
        }
    }

    /** 7-1 改調參值：沒給的欄位維持原值；{"reset":true} 回到 Constants 預設值 */
    private TunerHttpServer.Response handleGains(String method, String body) throws Exception {
        if (!method.equals("POST")) return TunerHttpServer.Response.error(400, "use GET or POST");
        if (publicMode == Mode.RUNNING) {
            return TunerHttpServer.Response.error(409, "run in progress, wait until it finishes or POST /api/stop");
        }

        JSONObject json = new JSONObject(body.isEmpty() ? "{}" : body);
        if (json.optBoolean("reset", false)) {
            commands.add(() -> {
                copyGains(AutoGains.defaults(), gains);
                gainsJson = buildGainsJson();
            });
            return TunerHttpServer.Response.ok("{\"ok\":true,\"reset\":true}");
        }

        // 7-1-1 先在 HTTP 執行緒檢查範圍，全部合法才丟給主迴圈套用
        final Double kPTranslation = readValue(json, "kPTranslation", kRangeKP);
        final Double kPTheta = readValue(json, "kPTheta", kRangeKP);
        final Double kPCrossTrack = readValue(json, "kPCrossTrack", kRangeKP);
        final Double maxAccelMps2 = readValue(json, "maxAccelMps2", kRangeAccelMps2);
        final Double maxDecelMps2 = readValue(json, "maxDecelMps2", kRangeAccelMps2);
        final Double maxLateralAccelMps2 = readValue(json, "maxLateralAccelMps2", kRangeAccelMps2);
        final Double kFThetaRadPerSec = readValue(json, "kFThetaRadPerSec", kRangeFThetaRadPerSec);
        final Double pathEndTimeoutSec = readValue(json, "pathEndTimeoutSec", kRangeEndTimeoutSec);

        commands.add(() -> {
            if (kPTranslation != null) gains.kPTranslation = kPTranslation;
            if (kPTheta != null) gains.kPTheta = kPTheta;
            if (kPCrossTrack != null) gains.kPCrossTrack = kPCrossTrack;
            if (maxAccelMps2 != null) gains.maxAccelMps2 = maxAccelMps2;
            if (maxDecelMps2 != null) gains.maxDecelMps2 = maxDecelMps2;
            if (maxLateralAccelMps2 != null) gains.maxLateralAccelMps2 = maxLateralAccelMps2;
            if (kFThetaRadPerSec != null) gains.kFThetaRadPerSec = kFThetaRadPerSec;
            if (pathEndTimeoutSec != null) gains.pathEndTimeoutSec = pathEndTimeoutSec;
            gainsJson = buildGainsJson();
        });
        return TunerHttpServer.Response.ok("{\"ok\":true}");
    }

    /** 7-2 開始跑一條測試路徑 */
    private TunerHttpServer.Response handleRun(String method, String body) throws Exception {
        if (!method.equals("POST")) return TunerHttpServer.Response.error(400, "use POST");
        if (!started) return TunerHttpServer.Response.error(409, "press START on Driver Station first");
        if (publicMode == Mode.RUNNING) return TunerHttpServer.Response.error(409, "run already in progress");

        JSONObject json = new JSONObject(body.isEmpty() ? "{}" : body);
        JSONArray segmentsJson = json.optJSONArray("segments");
        if (segmentsJson == null || segmentsJson.length() == 0) {
            return TunerHttpServer.Response.error(400, "segments is required");
        }
        if (segmentsJson.length() > kMaxSegments) {
            return TunerHttpServer.Response.error(400, "at most " + kMaxSegments + " segments");
        }

        // 7-2-1 讀取並檢查每段（這裡只做資料檢查，路徑在主迴圈建立）
        final List<SegmentSpec> specs = new ArrayList<>();
        double maxSpeedMps = DriveConstants.kMaxAchievableSpeedMps;
        for (int i = 0; i < segmentsJson.length(); i++) {
            JSONObject s = segmentsJson.getJSONObject(i);
            SegmentSpec spec = new SegmentSpec();
            String type = s.optString("type", "line");
            if (!type.equals("line") && !type.equals("curve")) {
                return TunerHttpServer.Response.error(400, "segment " + i + ": type must be line or curve");
            }
            spec.curve = type.equals("curve");
            spec.dxInches = s.optDouble("dxIn", 0.0);
            spec.dyInches = s.optDouble("dyIn", 0.0);
            spec.dHeadingDeg = s.optDouble("dHeadingDeg", 0.0);
            spec.speedMps = s.optDouble("speedMps", AutoConstants.kDefaultSegmentSpeedMps);
            if (!inOffsetRange(spec.dxInches) || !inOffsetRange(spec.dyInches)) {
                return TunerHttpServer.Response.error(400, "segment " + i + ": dxIn/dyIn must be within ±" + kMaxOffsetInches);
            }
            if (!isFinite(spec.dHeadingDeg) || Math.abs(spec.dHeadingDeg) > kMaxHeadingOffsetDeg) {
                return TunerHttpServer.Response.error(400, "segment " + i + ": dHeadingDeg must be within ±" + kMaxHeadingOffsetDeg);
            }
            if (!isFinite(spec.speedMps) || spec.speedMps <= 0.0 || spec.speedMps > maxSpeedMps) {
                return TunerHttpServer.Response.error(400, String.format(Locale.US,
                        "segment %d: speedMps must be 0 ~ %.2f", i, maxSpeedMps));
            }
            if (spec.curve) {
                JSONArray controls = s.optJSONArray("controlsIn");
                if (controls == null || controls.length() == 0) {
                    return TunerHttpServer.Response.error(400, "segment " + i + ": curve needs controlsIn [[dx,dy],...]");
                }
                spec.controlsInches = new double[controls.length()][];
                for (int k = 0; k < controls.length(); k++) {
                    JSONArray point = controls.getJSONArray(k);
                    double cx = point.getDouble(0);
                    double cy = point.getDouble(1);
                    if (!inOffsetRange(cx) || !inOffsetRange(cy)) {
                        return TunerHttpServer.Response.error(400, "segment " + i + ": control point out of range");
                    }
                    spec.controlsInches[k] = new double[]{cx, cy};
                }
            }
            specs.add(spec);
        }
        final boolean returnToStart = json.optBoolean("returnToStart", true);

        final int id = runIdGenerator.incrementAndGet();
        commands.add(() -> {
            // ! 主迴圈再檢查一次：兩個 run 請求可能在同一圈前後送到
            if (mode == Mode.RUNNING) return;
            startRun(id, specs, returnToStart);
        });
        return TunerHttpServer.Response.ok("{\"ok\":true,\"runId\":" + id + "}");
    }

    /** 7-3 取得測試結果 */
    private TunerHttpServer.Response handleRunResult(Map<String, String> query) {
        int id;
        try {
            id = Integer.parseInt(query.get("id"));
        } catch (Exception e) {
            return TunerHttpServer.Response.error(400, "id is required");
        }
        if (id == lastRunId && lastRunJson != null) {
            return TunerHttpServer.Response.ok(lastRunJson);
        }
        if (id > lastRunId) {
            return TunerHttpServer.Response.ok("{\"ok\":true,\"id\":" + id + ",\"done\":false}");
        }
        return TunerHttpServer.Response.error(404, "only the latest run is kept");
    }

    // =====================================================================
    // 8. 狀態 JSON / Telemetry
    // =====================================================================

    /** 每 kStateIntervalSec 秒產生一次狀態 JSON，給 HTTP 執行緒直接回傳 */
    private void publishState(boolean force) {
        if (!force && stateTimer.seconds() < kStateIntervalSec) return;
        stateTimer.reset();

        Pose2d pose = swerve.getPose();
        StringBuilder sb = new StringBuilder(512);
        sb.append(String.format(Locale.US,
                "{\"ok\":true,\"mode\":\"%s\",\"started\":%b,\"loopHz\":%.1f,\"voltage\":%.2f,"
                        + "\"pinpoint\":%s,\"pinpointBad\":%d,"
                        + "\"pose\":{\"xIn\":%.2f,\"yIn\":%.2f,\"headingDeg\":%.2f},"
                        + "\"runId\":%d,\"lastRunId\":%d,\"message\":%s,\"gains\":%s",
                mode, started, loopHz, swerve.getBatteryVolts(),
                TunerHttpServer.quote(swerve.getPinpointStatus()), watchdog.getBadCount(),
                DistanceUnit.METER.toInches(pose.getX()), DistanceUnit.METER.toInches(pose.getY()),
                Math.toDegrees(pose.getHeading()),
                runId, lastRunId, TunerHttpServer.quote(lastMessage), gainsJson));

        // 8-1 執行中：這段的即時誤差
        if (mode == Mode.RUNNING && segmentIndex < runners.size()) {
            SegmentRunner runner = runners.get(segmentIndex);
            FieldSpeeds output = runner.getLastOutput();
            sb.append(String.format(Locale.US,
                    ",\"segment\":{\"index\":%d,\"count\":%d,\"label\":%s,\"pausing\":%b,"
                            + "\"distErrCm\":%.2f,\"headingErrDeg\":%.2f,\"cmdSpeedMps\":%.3f,"
                            + "\"crossTrackCm\":%.2f}",
                    segmentIndex, runners.size(), TunerHttpServer.quote(runner.segment.label), pausing,
                    DistanceUnit.METER.toCm(runner.getDistanceErrorMeters()),
                    Math.toDegrees(runner.getHeadingErrorRad()),
                    output == null ? 0.0 : output.getSpeedMps(),
                    DistanceUnit.METER.toCm(runner.getCrossTrackErrorMeters())));
        }
        sb.append('}');
        stateJson = sb.toString();
    }

    /** 目前調參值（給 HTTP 和 telemetry） */
    private String buildGainsJson() {
        return String.format(Locale.US,
                "{\"kPTranslation\":%.4f,\"kPTheta\":%.4f,\"kPCrossTrack\":%.4f,"
                        + "\"maxAccelMps2\":%.4f,\"maxDecelMps2\":%.4f,\"maxLateralAccelMps2\":%.4f,"
                        + "\"kFThetaRadPerSec\":%.4f,\"pathEndTimeoutSec\":%.4f}",
                gains.kPTranslation, gains.kPTheta, gains.kPCrossTrack,
                gains.maxAccelMps2, gains.maxDecelMps2, gains.maxLateralAccelMps2,
                gains.kFThetaRadPerSec, gains.pathEndTimeoutSec);
    }

    /** 一次測試的完整結果 */
    private String buildRunJson(boolean aborted, String reason) {
        StringBuilder sb = new StringBuilder(1024);
        sb.append(String.format(Locale.US,
                "{\"ok\":true,\"id\":%d,\"done\":true,\"aborted\":%b,\"reason\":%s,\"gains\":%s,\"segments\":[",
                runId, aborted, TunerHttpServer.quote(reason), gainsJson));
        for (int i = 0; i < stats.size(); i++) {
            if (i > 0) sb.append(',');
            sb.append(stats.get(i).toJson());
        }
        sb.append("]}");
        return sb.toString();
    }

    private void showTelemetry() {
        if (telemetryTimer.seconds() < kTelemetryIntervalSec) return;
        telemetryTimer.reset();

        telemetry.addData("網址", serverError == null
                ? "http://192.168.43.1:" + kHttpPort : "伺服器啟動失敗：" + serverError);
        telemetry.addData("模式", "%s%s", mode, started ? "" : "（按 START 才能跑）");
        telemetry.addData("迴圈", "%.0f Hz", loopHz);
        telemetry.addData("Pinpoint", swerve.getPinpointStatus());
        if (mode == Mode.RUNNING && segmentIndex < runners.size()) {
            SegmentRunner runner = runners.get(segmentIndex);
            telemetry.addData("段", "%d / %d：%s", segmentIndex + 1, runners.size(), runner.segment.label);
            telemetry.addData("誤差", "%.1f cm / %.1f°",
                    DistanceUnit.METER.toCm(runner.getDistanceErrorMeters()),
                    Math.toDegrees(runner.getHeadingErrorRad()));
        }
        if (!lastMessage.isEmpty()) telemetry.addData("訊息", lastMessage);

        // 8-2 調好的值要手動抄回 Constants.AutoConstants
        telemetry.addLine("── 抄回 AutoConstants ──");
        telemetry.addLine(String.format(Locale.US, "kPTranslation = %.3f", gains.kPTranslation));
        telemetry.addLine(String.format(Locale.US, "kPThetaController = %.3f", gains.kPTheta));
        telemetry.addLine(String.format(Locale.US, "kPCrossTrack = %.3f", gains.kPCrossTrack));
        telemetry.addLine(String.format(Locale.US, "kMaxAccelerationMetersPerSecondSquared = %.3f", gains.maxAccelMps2));
        telemetry.addLine(String.format(Locale.US, "kMaxDecelMetersPerSecondSquared = %.3f", gains.maxDecelMps2));
        telemetry.addLine(String.format(Locale.US, "kMaxLateralAccelMps2 = %.3f", gains.maxLateralAccelMps2));
        swerve.addTelemetry(telemetry);
        telemetry.update();
    }

    // =====================================================================
    // 9. 工具方法
    // =====================================================================

    /** 迴圈頻率：用 getRuntime() 差值做指數平滑 */
    private void updateLoopHz() {
        double nowSec = getRuntime();
        double periodSec = nowSec - lastLoopRuntimeSec;
        lastLoopRuntimeSec = nowSec;
        if (periodSec > 1e-4) loopHz = loopHz * 0.9 + (1.0 / periodSec) * 0.1;
    }

    /** 讀一個調參值：沒給回傳 null；超出 {最小, 最大} 丟錯（HTTP 回 500 + 訊息） */
    private static Double readValue(JSONObject json, String key, double[] range) {
        if (!json.has(key) || json.isNull(key)) return null;
        double v = json.optDouble(key, Double.NaN);
        if (!isFinite(v) || v < range[0] || v > range[1]) {
            throw new IllegalArgumentException(key + " must be " + range[0] + " ~ " + range[1]);
        }
        return v;
    }

    private static boolean inOffsetRange(double inches) {
        return isFinite(inches) && Math.abs(inches) <= kMaxOffsetInches;
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    /** 只複製調參工具會改的欄位（其他欄位本來就跟 defaults 相同） */
    private static void copyGains(AutoGains from, AutoGains to) {
        to.kPTranslation = from.kPTranslation;
        to.kPTheta = from.kPTheta;
        to.kPCrossTrack = from.kPCrossTrack;
        to.maxAccelMps2 = from.maxAccelMps2;
        to.maxDecelMps2 = from.maxDecelMps2;
        to.maxLateralAccelMps2 = from.maxLateralAccelMps2;
        to.kFThetaRadPerSec = from.kFThetaRadPerSec;
        to.pathEndTimeoutSec = from.pathEndTimeoutSec;
    }

    // =====================================================================
    // 10. 內部類別
    // =====================================================================

    private enum Mode {
        IDLE,
        RUNNING
    }

    /** 10-1 電腦送來的一段（起點車子座標，單位 in / deg） */
    private static final class SegmentSpec {
        boolean curve;
        double dxInches;
        double dyInches;
        double dHeadingDeg;
        double speedMps;
        double[][] controlsInches;   // 曲線控制點 {dx, dy}，直線段為 null
    }

    /** 10-2 一段的統計（主迴圈更新） */
    private static final class SegmentStats {
        final PathSegment segment;
        String result = "NOT_RUN";
        double timeSec = 0.0;               // 單位 s：到點花多久（含 settle）
        double maxCmdSpeedMps = 0.0;        // 單位 m/s：指令速度最大值
        double maxActualSpeedMps = 0.0;     // 單位 m/s：Pinpoint 位置差分的速度最大值
        double overshootMeters = 0.0;       // 單位 m：沿進場方向超過終點的最大距離
        double headingOvershootRad = 0.0;   // 單位 rad：朝向轉過頭的最大角度
        double maxCrossTrackMeters = 0.0;   // 單位 m：路線最大偏離（曲線 = 離曲線；直線 = 離起點→終點連線）
        double maxDriftMeters = 0.0;        // 單位 m：原地轉時離起點的最大距離（Pinpoint pod offset 檢查）
        double finalDistMeters = 0.0;       // 單位 m：到點時的位置誤差
        double finalHeadingRad = 0.0;       // 單位 rad：到點時的朝向誤差
        double loopSumSec = 0.0;            // 單位 s：這段所有迴圈時間加總（算平均）
        double maxLoopSec = 0.0;            // 單位 s：這段最長的一圈
        int loopCount = 0;
        private double approachUx = 0.0;    // 進場方向單位向量（場地座標）
        private double approachUy = 0.0;
        private double startXMeters = 0.0;  // 這段起點（場地座標，單位 m）
        private double startYMeters = 0.0;
        private boolean turnInPlace = false; // true = 原地轉的段（起點到終點 ≤ 1 cm）
        private int headingSign = 0;        // 一開始要轉的方向（+1 逆時針 / −1 順時針 / 0 未定）

        SegmentStats(PathSegment segment) {
            this.segment = segment;
        }

        /** 這段開始：決定進場方向（直線 = 起點 → 終點；曲線 = 終點切線） */
        void begin(Pose2d startPose) {
            result = "RUNNING";
            startXMeters = startPose.getX();
            startYMeters = startPose.getY();
            if (segment.isCurve()) {
                double[] tangent = segment.curve.getTangent(segment.curve.getLengthMeters());
                approachUx = tangent[0];
                approachUy = tangent[1];
            } else {
                double dx = segment.targetPose.getX() - startPose.getX();
                double dy = segment.targetPose.getY() - startPose.getY();
                double lengthMeters = Math.hypot(dx, dy);
                // * 原地轉的段沒有進場方向，不算位置過衝
                if (lengthMeters > 0.01) {
                    approachUx = dx / lengthMeters;
                    approachUy = dy / lengthMeters;
                } else {
                    turnInPlace = true;
                }
            }
        }

        void update(SegmentRunner runner, Pose2d pose, Pose2d lastPose, double dtSec, AutoGains gains) {
            // 10-2-1 速度
            FieldSpeeds output = runner.getLastOutput();
            if (output != null) maxCmdSpeedMps = Math.max(maxCmdSpeedMps, output.getSpeedMps());
            if (lastPose != null && dtSec > 1e-3) {
                double speedMps = Math.hypot(pose.getX() - lastPose.getX(), pose.getY() - lastPose.getY()) / dtSec;
                maxActualSpeedMps = Math.max(maxActualSpeedMps, speedMps);
            }

            // 10-2-2 位置過衝：(目前 − 終點) 投影到進場方向，> 0 代表超過
            double pastMeters = (pose.getX() - segment.targetPose.getX()) * approachUx
                    + (pose.getY() - segment.targetPose.getY()) * approachUy;
            overshootMeters = Math.max(overshootMeters, pastMeters);

            // 10-2-3 朝向過衝：誤差變號（往反方向）就是轉過頭
            double headingErrorRad = runner.getHeadingErrorRad();
            if (headingSign == 0 && Math.abs(headingErrorRad) > gains.headingDeadbandRad) {
                headingSign = headingErrorRad > 0 ? 1 : -1;
            }
            if (headingSign != 0) {
                headingOvershootRad = Math.max(headingOvershootRad, -headingSign * headingErrorRad);
            }

            // 10-2-4 路線偏離
            // * 曲線：CurveFollower 算好的離曲線距離
            // * 直線：(目前 − 起點) 與進場方向的外積 = 離起點→終點連線的垂直距離
            // * 直線也記錄，才看得出輪向誤差 / 背隙讓直線走成弧線
            double crossTrackMeters;
            if (segment.isCurve()) {
                crossTrackMeters = runner.getCrossTrackErrorMeters();
            } else {
                crossTrackMeters = (pose.getX() - startXMeters) * approachUy
                        - (pose.getY() - startYMeters) * approachUx;
            }
            maxCrossTrackMeters = Math.max(maxCrossTrackMeters, Math.abs(crossTrackMeters));

            // 10-2-5 原地轉的位置漂移
            // ! 漂移大（> 1 cm）通常是 Pinpoint pod offset 不準，不是控制問題
            if (turnInPlace) {
                double driftMeters = Math.hypot(pose.getX() - startXMeters, pose.getY() - startYMeters);
                maxDriftMeters = Math.max(maxDriftMeters, driftMeters);
            }

            // 10-2-6 迴圈時間（dt 是主迴圈量的實際時間，沒有經過 kMaxControlDtSec 限制）
            if (dtSec > 0.0) {
                loopSumSec += dtSec;
                maxLoopSec = Math.max(maxLoopSec, dtSec);
                loopCount++;
            }
        }

        void finish(SegmentRunner runner, double elapsedSec) {
            // * END_TIMEOUT = 尾端逾時才換段（沒停穩），調 kP / kF 時要看這個
            // * SEGMENT_TIMEOUT = 超過預估時間還沒到點（被擋住，或速度 / 加速度設太低）
            if (runner.endedBySegmentTimeout()) {
                result = "SEGMENT_TIMEOUT";
            } else {
                result = runner.endedByTimeout() ? "END_TIMEOUT" : "OK";
            }
            timeSec = elapsedSec;
            finalDistMeters = runner.getDistanceErrorMeters();
            finalHeadingRad = runner.getHeadingErrorRad();
        }

        String toJson() {
            // * 不是原地轉的段，漂移給 null（電腦端印 "-"）
            String driftCm = turnInPlace
                    ? String.format(Locale.US, "%.2f", DistanceUnit.METER.toCm(maxDriftMeters)) : "null";
            double avgLoopMs = loopCount > 0 ? loopSumSec / loopCount * 1000.0 : 0.0;
            return String.format(Locale.US,
                    "{\"label\":%s,\"type\":\"%s\",\"result\":%s,\"speedLimitMps\":%.3f,\"timeSec\":%.3f,"
                            + "\"finalDistCm\":%.2f,\"finalHeadingDeg\":%.2f,\"overshootCm\":%.2f,"
                            + "\"headingOvershootDeg\":%.2f,\"maxCmdSpeedMps\":%.3f,\"maxActualSpeedMps\":%.3f,"
                            + "\"maxCrossTrackCm\":%.2f,\"maxDriftCm\":%s,\"avgLoopMs\":%.1f,\"maxLoopMs\":%.1f}",
                    TunerHttpServer.quote(segment.label), segment.isCurve() ? "curve" : "line",
                    TunerHttpServer.quote(result), segment.maxSpeedMps, timeSec,
                    DistanceUnit.METER.toCm(finalDistMeters), Math.toDegrees(finalHeadingRad),
                    DistanceUnit.METER.toCm(overshootMeters), Math.toDegrees(headingOvershootRad),
                    maxCmdSpeedMps, maxActualSpeedMps, DistanceUnit.METER.toCm(maxCrossTrackMeters),
                    driftCm, avgLoopMs, maxLoopSec * 1000.0);
        }
    }
}
