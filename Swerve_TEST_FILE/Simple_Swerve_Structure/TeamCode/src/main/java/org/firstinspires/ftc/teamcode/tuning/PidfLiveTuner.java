package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;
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
 * ! 四顆 pod 的轉向會真的轉動，測試前確認輪子附近沒有手和線。
 * ! 調好的值不會自動寫回 Constants，要手動抄到 DriveConstants 2-7。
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
 *  10. 內部類別：Trial、Mode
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

    // =====================================================================
    // 2. 欄位：硬體
    // =====================================================================

    private final SwerveModule[] modules = new SwerveModule[4];   // 順序 FL, FR, BL, BR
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

    // =====================================================================
    // 5. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        // 5-1 Bulk read 改手動：每個 loop 清一次快取，同一個 loop 內重複讀不會再觸發讀取
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        voltageSensor = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;

        // 5-2 建立四顆模組（PIDF 初始值 = Constants）
        for (int i = 0; i < 4; i++) {
            modules[i] = new SwerveModule(hardwareMap, DriveConstants.kAllPods[i]);
            podNames[i] = modules[i].getName();
        }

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
        if (publicMode == Mode.TRIAL) {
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
        if (publicMode == Mode.TRIAL) return TunerHttpServer.Response.error(409, "trial already running");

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

    // =====================================================================
    // 8. 狀態 JSON / Telemetry
    // =====================================================================

    /** 每 kStateIntervalSec 秒產生一次狀態 JSON，給 HTTP 執行緒直接回傳 */
    private void publishState(boolean force) {
        if (!force && stateTimer.seconds() < kStateIntervalSec) return;
        stateTimer.reset();

        StringBuilder sb = new StringBuilder(1024);
        sb.append(String.format(Locale.US,
                "{\"ok\":true,\"mode\":\"%s\",\"started\":%b,\"loopHz\":%.1f,\"voltage\":%.2f,"
                        + "\"runtimeSec\":%.3f,\"targetDeg\":%.2f,\"runningTrialId\":%d,"
                        + "\"trialProgress\":%.3f,\"lastTrialId\":%d,\"pods\":[",
                mode, started, loopHz, readVoltage(), getRuntime(), Math.toDegrees(targetRad),
                runningTrialId, runningTrialProgress, lastTrialId));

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
        for (SwerveModule m : modules) m.update();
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

    private enum Mode { IDLE, HOLD, TRIAL }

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
}
