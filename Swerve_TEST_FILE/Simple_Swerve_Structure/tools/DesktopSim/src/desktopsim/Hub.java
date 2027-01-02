package desktopsim;

import com.sun.net.httpserver.Headers;
import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.BindException;
import java.net.HttpURLConnection;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

/**
 * 啟動中心：Android Studio 上方選「DesktopSim」按 ▶（或點兩下 run.bat）就一次全開，瀏覽器只要記 http://localhost:8099
 * ! 只收這台電腦自己的要求：這裡能讓車子動，也能執行 AI 程式
 */
public final class Hub {

    // =====================================================================
    // 1. 常數與欄位
    // =====================================================================

    // 1-1 port
    private static final int kShift = Integer.getInteger("hub.shift", 0);
    private static final int kPort = 8099 + kShift;
    private static final int kPracticePort = 8097 + kShift;
    private static final int kHandPort = 8098 + kShift;
    private static final int kDrivePort = 8780 + kShift;
    private static final int kHubTunerPort = 8095 + kShift;
    private static final String kWifiHost = "http://192.168.43.1:";

    // 1-2 等多久
    private static final int kConnectMillis = 800;         // 單位 ms
    private static final int kReadMillis = 2500;           // 單位 ms
    private static final int kFailsToSearch = 3;           // 連續幾次失敗就重新找機器
    private static final int kAskSec = 180;                // AI 最多想多久

    // 1-3 AI：要換模型改這裡
    private static final String kClaudeModel = "claude-opus-5-6";
    private static final String kTuneModel = "claude-sonnet-5-6";   // 自動調參評分、遙控模擬器裡的「問 AI」用
    private static final String kEffort = "medium";
    private static final String kDecideEffort = "low";
    private static final int kDecideSec = 60;

    private static Path page;                              // 調參網頁的檔案
    private static Path drivePage;                         // 遙控模擬器的網頁
    private static Path teamcode;
    private static final List<Process> children = new CopyOnWriteArrayList<>();
    private static final AtomicReference<Process> asking = new AtomicReference<>();   // 正在回答的 AI
    private static final AtomicReference<Process> deciding = new AtomicReference<>(); // 正在決定下一輪數字的 AI

    private static volatile boolean hubTunerOn;            // true = Driver Hub 正在跑 Swerve_Tuner

    // 1-4 真的機器：Swerve_Tuner 與 Driver Hub 是兩個服務，各找各的
    private static final RobotLink tuner = new RobotLink(8099, 8096 + kShift, "/api/state");
    private static final RobotLink station = new RobotLink(8100, 8094 + kShift, "/api/info");

    /** 機器上的一個服務在哪裡 */
    private static final class RobotLink {
        final int robotPort, usbPort;
        final String probe;                        // 問這個網址，有回答就是它
        // ! 斷線時不清掉：重新找的時候，STOP 還是要繼續往原本的地方送
        volatile String base;                      // null = 還沒找到過
        volatile int fails = kFailsToSearch;       // 連續失敗幾次
        volatile long wantedNanos = System.nanoTime() - TimeUnit.MINUTES.toNanos(1);
        final AtomicBoolean searching = new AtomicBoolean();

        RobotLink(int robotPort, int usbPort, String probe) {
            this.robotPort = robotPort;
            this.usbPort = usbPort;
            this.probe = probe;
        }

        boolean isLost() {
            return base == null || fails >= kFailsToSearch;
        }

        String wifiBase() {
            return kWifiHost + robotPort;
        }
    }

    private Hub() {
    }

    // =====================================================================
    // 2. 主程式
    // =====================================================================

    /** 參數：TeamCode 的 assets 資料夾、遙控模擬器的 web 資料夾 */
    public static void main(String[] args) throws Exception {
        String assets = args[0], driveWeb = args[1];
        boolean quiet = Arrays.asList(args).contains("--quiet");
        page = Path.of(assets, "swerve_tuner", "index.html");
        drivePage = Path.of(driveWeb, "index.html");
        teamcode = Path.of(assets, "..", "java", "org", "firstinspires", "ftc", "teamcode").normalize();
        System.setProperty("sun.net.http.retryPost", "false");   // ! 自動重送 POST 會讓「開始」執行兩次
        System.setProperty("sun.net.httpserver.nodelay", "true");

        HttpServer server;
        try {
            server = HttpServer.create(new InetSocketAddress(InetAddress.getLoopbackAddress(), kPort), 0);
        } catch (BindException e) {
            System.out.println("已經開著了，直接打開網頁");
            if (!quiet) openBrowser();
            return;
        }
        server.setExecutor(Executors.newCachedThreadPool());
        server.createContext("/", Hub::handle);

        // ! 關掉視窗時要一起關，不然 port 會被占住，下次開不起來
        Runtime.getRuntime().addShutdownHook(new Thread(() -> children.forEach(Hub::kill)));
        startSimulators(assets, driveWeb);
        watchHubTuner();
        server.start();
        System.out.println("全部打開了：http://localhost:" + kPort + "（關掉這個視窗就全部結束）");
        if (!quiet) openBrowser();
    }

    /** 調參練習與遙控模擬器；換車時遙控模擬器會用 kRestartExitCode 結束，兩個都要重開才會是同一台車 */
    private static void startSimulators(String assets, String driveWeb) throws IOException {
        String data = System.getProperty("sim.data", "");
        Path robot = Path.of(data, "robot.txt"), practice = Path.of(System.getProperty("java.io.tmpdir"), "desktopsim");
        if (!data.isEmpty() && Files.exists(robot)) {   // 調參練習用暫存資料夾
            Files.createDirectories(practice);
            Files.copy(robot, practice.resolve("robot.txt"), StandardCopyOption.REPLACE_EXISTING);
        }
        Process tuner = startChild("-Dsim.port=" + kPracticePort, "-Dsim.handPort=" + kHandPort, "-Dsim.speed=" + System.getProperty("sim.speed", "1"),
                "-Dsim.assets=" + assets, "desktopsim.TunerSim");
        Process drive = startChild("-Dsim.hubTunerPort=" + kHubTunerPort, "-Dsim.data=" + data, "-Dsim.hubUrl=http://localhost:" + kPort, "desktopsim.SwerveDesktopSim", driveWeb, String.valueOf(kDrivePort));
        drive.onExit().thenAccept(ended -> {
            if (ended.exitValue() != AppUtil.kRestartExitCode) return;
            kill(tuner);
            tuner.onExit().join();   // port 放開了才能再開
            children.clear();
            try {
                startSimulators(assets, driveWeb);
            } catch (IOException e) {
                System.out.println("! 換車後重開不了模擬器：" + e.getMessage());
            }
        });
    }

    /** 用同一份編譯結果再開一個 Java 程式 */
    private static Process startChild(String... args) throws IOException {
        List<String> command = new ArrayList<>(List.of(Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                "--enable-native-access=ALL-UNNAMED", "-Dstdout.encoding=UTF-8", "-Dstderr.encoding=UTF-8", "-cp", System.getProperty("java.class.path")));
        command.addAll(Arrays.asList(args));
        ProcessBuilder builder = new ProcessBuilder(command);
        builder.redirectOutput(ProcessBuilder.Redirect.DISCARD).redirectError(ProcessBuilder.Redirect.INHERIT);
        Process child = builder.start();
        children.add(child);
        return child;
    }

    private static void openBrowser() throws IOException {
        new ProcessBuilder("rundll32", "url.dll,FileProtocolHandler", "http://localhost:" + kPort).start();
    }

    // =====================================================================
    // 3. 收到要求
    // =====================================================================

    private static void handle(HttpExchange exchange) throws IOException {
        try (exchange) {
            if (!isFromThisPage(exchange)) {
                reply(exchange, 403, error("只能從這台電腦的網頁使用"));
                return;
            }
            String path = exchange.getRequestURI().getRawPath();
            if (path.startsWith("/practice/")) forward(exchange, "http://127.0.0.1:" + (hubTunerOn ? kHubTunerPort : kPracticePort), "/practice");
            else if (path.equals("/hub/push")) forward(exchange, "http://127.0.0.1:" + (hubTunerOn ? kDrivePort : kHandPort), "/hub");
            else if (path.startsWith("/robot/")) forwardToRobot(exchange, tuner, "/robot");
            else if (path.startsWith("/station/")) forwardToRobot(exchange, station, "/station");
            else if (path.equals("/station")) sendPage(exchange, Files.readString(drivePage), "SAMEORIGIN");
            else if (path.equals("/field.png")) sendFile(exchange, "image/png", Files.readAllBytes(drivePage.resolveSibling("field.png")));
            else if (path.equals("/hub/info")) reply(exchange, 200, info());
            else if (path.equals("/hub/ai")) reply(exchange, 200, account("engine=codex".equals(exchange.getRequestURI().getQuery())).toJson());
            else if (path.equals("/hub/ask")) ask(exchange);
            else if (path.equals("/hub/cancel")) cancel(exchange);
            else if (path.equals("/hub/login")) login(exchange);
            else if (path.equals("/hub/constants")) writeConstants(exchange);
            else if (path.equals("/") || path.equals("/index.html")) sendPage(exchange,
                    Files.readString(page).replaceFirst("<body[^>]*>", "$0<script src=\"/boot.js\"></script>"), "DENY");
            else if (path.equals("/car.js")) sendFile(exchange, "text/javascript; charset=utf-8", Files.readAllBytes(drivePage.resolveSibling("car.js")));
            else if (path.equals("/boot.js")) sendFile(exchange, "text/javascript; charset=utf-8", Files.readAllBytes(drivePage.resolveSibling("boot.js")));
            else if (path.equals("/boot.bin.gz")) sendFile(exchange, "application/octet-stream", Files.readAllBytes(drivePage.resolveSibling("boot.bin.gz")));
            else reply(exchange, 404, error("沒有這個網址"));
        } catch (JSONException e) {
            reply(exchange, 400, error("格式不對：" + e.getMessage()));
        }
    }

    /** ! 別的網站也能對 localhost 送要求：檢查 Host 與 Origin，不是我們自己的網頁就不理 */
    private static boolean isFromThisPage(HttpExchange exchange) {
        List<String> mine = List.of("localhost:" + kPort, "127.0.0.1:" + kPort);
        Headers headers = exchange.getRequestHeaders();
        String host = headers.getFirst("Host"), origin = headers.getFirst("Origin"), site = headers.getFirst("Sec-Fetch-Site");
        if (host == null || !mine.contains(host)) return false;
        if (origin != null && !mine.contains(origin.replaceFirst("^http://", ""))) return false;
        return site == null || site.equals("same-origin") || site.equals("none") || List.of("/", "/station").contains(exchange.getRequestURI().getPath());
    }

    /** 檔案每次重讀，改網頁不用重開 */
    private static void sendPage(HttpExchange exchange, String html, String frames) throws IOException {
        exchange.getResponseHeaders().set("X-Frame-Options", frames);
        sendFile(exchange, "text/html; charset=utf-8", html.getBytes(StandardCharsets.UTF_8));
    }

    private static void sendFile(HttpExchange exchange, String type, byte[] data) throws IOException {
        exchange.getResponseHeaders().set("Content-Type", type);
        exchange.getResponseHeaders().set("Cache-Control", "no-store");
        exchange.sendResponseHeaders(200, data.length);
        exchange.getResponseBody().write(data);
    }

    /** POST {"edits":[{"file","where","name","value"}]}：使用者按了「寫進程式」 */
    private static void writeConstants(HttpExchange exchange) throws IOException, JSONException {
        String body = new String(exchange.getRequestBody().readAllBytes(), StandardCharsets.UTF_8);
        List<ConstantsWriter.Edit> edits = ConstantsWriter.parse(body);
        try {
            reply(exchange, 200, new JSONObject(ConstantsWriter.reply(teamcode, edits, "check=1".equals(exchange.getRequestURI().getQuery()), ConstantsWriter.robotOf(body))));
        } catch (IllegalArgumentException e) {
            reply(exchange, 400, error(e.getMessage()));
        } catch (IOException e) {
            reply(exchange, 500, error("檔案寫不進去：" + e.getMessage()));
        }
    }

    private static JSONObject info() throws JSONException {
        return new JSONObject().put("ok", true).put("hub", true).put("constants", true).put("driveUrl", "http://localhost:" + kDrivePort)
                .put("claude", findClaude() != null).put("codex", findCodex() != null).put("adb", findAdb() != null)
                .put("model", kClaudeModel).put("tuneModel", kTuneModel)
                .put("robot", tuner.isLost() ? JSONObject.NULL : tuner.base.equals(tuner.wifiBase()) ? "wifi" : "usb");
    }

    // =====================================================================
    // 4. 轉送到模擬或機器
    // =====================================================================

    /** 每 0.2 秒問一次遙控模擬器：Driver Hub 是不是在跑 Swerve_Tuner */
    private static void watchHubTuner() {
        Thread thread = new Thread(() -> {
            while (true) {
                try {
                    Thread.sleep(200);
                    HttpURLConnection connection = (HttpURLConnection) new URL("http://127.0.0.1:" + kDrivePort + "/api/tuner").openConnection();
                    connection.setConnectTimeout(kConnectMillis);
                    connection.setReadTimeout(kReadMillis);
                    try (InputStream in = connection.getInputStream()) {
                        hubTunerOn = new String(in.readAllBytes(), StandardCharsets.UTF_8).contains("true");
                    }
                } catch (IOException e) {
                    hubTunerOn = false;   // 還沒開好，或關掉了
                } catch (InterruptedException e) {
                    return;
                }
            }
        });
        thread.setDaemon(true);
        thread.start();
    }

    private static void forwardToRobot(HttpExchange exchange, RobotLink link, String prefix) throws IOException {
        link.wantedNanos = System.nanoTime();
        String base = link.base;
        if (base == null) {
            searchRobot(link);
            reply(exchange, 502, error("還沒找到機器"));
            return;
        }
        if (forward(exchange, base, prefix)) {
            link.fails = 0;
        } else if (++link.fails >= kFailsToSearch) {
            searchRobot(link);
        }
    }

    /** 原封不動轉送 */
    private static boolean forward(HttpExchange exchange, String base, String prefix) throws IOException {
        byte[] body = exchange.getRequestBody().readAllBytes(), answer;
        int code;
        try {
            HttpURLConnection connection = (HttpURLConnection) new URL(base
                    + exchange.getRequestURI().toString().substring(prefix.length())).openConnection();
            connection.setConnectTimeout(kConnectMillis);
            connection.setReadTimeout(kReadMillis);
            connection.setUseCaches(false);
            connection.setRequestMethod(exchange.getRequestMethod());
            // * 沿用 keep-alive 連線：每個 tick 都重新握手會拖慢畫面；機器重開時連線壞掉，下一次會自動重連
            if (exchange.getRequestMethod().equals("POST")) {
                connection.setDoOutput(true);
                connection.setFixedLengthStreamingMode(body.length);
                try (OutputStream out = connection.getOutputStream()) {
                    out.write(body);
                }
            }
            code = connection.getResponseCode();
            try (InputStream in = code >= 400 ? connection.getErrorStream() : connection.getInputStream()) {
                answer = in == null ? new byte[0] : in.readAllBytes();
            }
        } catch (IOException e) {
            reply(exchange, 502, error("連不到"));
            return false;
        }
        exchange.getResponseHeaders().set("Content-Type", "application/json; charset=utf-8");
        exchange.getResponseHeaders().set("Cache-Control", "no-store");
        exchange.sendResponseHeaders(code, answer.length == 0 ? -1 : answer.length);
        if (answer.length > 0) exchange.getResponseBody().write(answer);
        return true;
    }

    // =====================================================================
    // 5. 找機器：USB 或 Wi-Fi
    // =====================================================================

    /** 在背景找，找到（或自己恢復）為止 */
    private static void searchRobot(RobotLink link) {
        if (!link.searching.compareAndSet(false, true)) return;
        Thread thread = new Thread(() -> {
            try {
                while (link.isLost() && System.nanoTime() - link.wantedNanos < TimeUnit.SECONDS.toNanos(10)) {
                    String found = findByUsb(link);
                    if (found == null && answers(link, link.wifiBase())) found = link.wifiBase();
                    if (found == null) {
                        Thread.sleep(1000);
                        continue;
                    }
                    link.base = found;
                    link.fails = 0;
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            } finally {
                link.searching.set(false);
            }
        });
        thread.setDaemon(true);
        thread.start();
    }

    /** 插著 USB 的每一台都試：手機也會出現在 adb 裡，要真的有回答才算 */
    private static String findByUsb(RobotLink link) {
        String adb = findAdb();
        if (adb == null) return null;
        for (String line : run(8, adb, "devices").split("\\R")) {
            String[] parts = line.trim().split("\\s+");
            if (parts.length != 2 || !parts[1].equals("device") || parts[0].contains(":")) continue;
            run(5, adb, "-s", parts[0], "forward", "tcp:" + link.usbPort, "tcp:" + link.robotPort);
            String base = "http://127.0.0.1:" + link.usbPort;
            if (answers(link, base)) return base;
        }
        return null;
    }

    private static boolean answers(RobotLink link, String base) {
        try {
            HttpURLConnection connection = (HttpURLConnection) new URL(base + link.probe).openConnection();
            connection.setConnectTimeout(kConnectMillis);
            connection.setReadTimeout(kReadMillis);
            connection.setRequestProperty("Connection", "close");
            try (InputStream in = connection.getInputStream()) {
                return new JSONObject(new String(in.readAllBytes(), StandardCharsets.UTF_8)).has("ok");
            }
        } catch (IOException | JSONException e) {
            return false;
        }
    }

    private static String findAdb() {
        String home = System.getenv("ANDROID_HOME");
        return firstFile(home == null ? null : home + "\\platform-tools\\adb.exe",
                System.getenv("LOCALAPPDATA") + "\\Android\\Sdk\\platform-tools\\adb.exe");
    }

    // =====================================================================
    // 6. 問 AI
    // =====================================================================

    /** POST {"engine":"claude"|"codex","system":"…","prompt":"…","quick":true 自動調參評分,"live":true 遙控模擬器裡問} */
    static void ask(HttpExchange exchange) throws IOException, JSONException {
        JSONObject json = new JSONObject(new String(exchange.getRequestBody().readAllBytes(), StandardCharsets.UTF_8));
        boolean codex = json.getString("engine").equals("codex"), quick = json.optBoolean("quick");
        String claudeModel = quick || json.optBoolean("live") ? kTuneModel : kClaudeModel;
        AtomicReference<Process> slot = quick ? deciding : asking;
        String effort = quick ? kDecideEffort : kEffort;
        int limitSec = quick ? kDecideSec : kAskSec;
        String program = codex ? findCodex() : findClaude();
        Account account = new Account(codex);
        exchange.getResponseHeaders().set("Content-Type", "application/x-ndjson; charset=utf-8");
        exchange.getResponseHeaders().set("Cache-Control", "no-store");
        exchange.sendResponseHeaders(200, 0);
        OutputStream out = exchange.getResponseBody();
        if (program == null) {
            line(out, new JSONObject().put("error", "這台電腦沒有裝 " + account.name).put("setup", true));
            return;
        }
        line(out, new JSONObject().put("by", codex ? "codex" : "claude").put("model", codex ? account.model : claudeModel).put("service", account.service));

        // 6-1 在空的資料夾執行，才不會讀到專案的設定
        Path folder = Files.createTempDirectory("swerve-ask"), system = folder.resolve("system.txt");
        List<String> command = new ArrayList<>(List.of(program));
        String prompt = json.getString("prompt");
        if (codex) {
            prompt = json.getString("system") + "\n\n不要執行任何指令，直接用下面的資料回答。\n\n" + prompt;
            command.addAll(List.of("exec", "--skip-git-repo-check", "--ephemeral", "--sandbox", "read-only",
                    "--disable", "shell_tool", "--disable", "unified_exec", "--disable", "apps", "--disable", "plugins",
                    "-c", "model_reasoning_effort=" + effort, "--json", "-"));
        } else {
            Files.writeString(system, json.getString("system"));
            command.addAll(List.of("-p", "--model", claudeModel, "--effort", effort, "--system-prompt-file", system.toString(),
                    "--tools", "", "--safe-mode", "--strict-mcp-config", "--no-session-persistence",
                    "--output-format", "stream-json", "--include-partial-messages", "--verbose"));
        }
        ProcessBuilder builder = new ProcessBuilder(command).directory(folder.toFile()).redirectErrorStream(true);
        builder.environment().put("CLAUDE_CODE_MAX_RETRIES", "2");
        builder.environment().remove("CLAUDECODE");

        // 6-2 一次只問一題：新的問題進來，舊的就不用想了
        Process process = builder.start(), previous = slot.getAndSet(process);
        if (previous != null) kill(previous);
        AtomicBoolean timedOut = new AtomicBoolean();
        Thread timer = new Thread(() -> {
            try {
                if (process.waitFor(limitSec, TimeUnit.SECONDS)) return;
                timedOut.set(true);
                kill(process);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        });
        timer.setDaemon(true);
        timer.start();
        try {
            try (OutputStream in = process.getOutputStream()) {
                in.write(prompt.getBytes(StandardCharsets.UTF_8));
            } catch (IOException e) {
            }
            relay(process, out, account, timedOut, slot);
        } finally {
            kill(process);
            timer.interrupt();
            slot.compareAndSet(process, null);
            Files.deleteIfExists(system);
            Files.deleteIfExists(folder);
        }
    }

    /** 把兩種程式的輸出整理成同一種格式，邊想邊送給網頁 */
    private static void relay(Process process, OutputStream out, Account account, AtomicBoolean timedOut, AtomicReference<Process> slot) throws IOException, JSONException {
        String failure = "", other = "";
        boolean answered = false, complete = false;
        BufferedReader reader = new BufferedReader(new InputStreamReader(process.getInputStream(), StandardCharsets.UTF_8));
        for (String text; (text = reader.readLine()) != null; ) {
            if (!text.startsWith("{")) {
                if (!text.isBlank()) other = text;
                continue;
            }
            JSONObject event;
            try {
                event = new JSONObject(text);
            } catch (JSONException e) {
                continue;
            }
            String delta = "", type = event.optString("type");
            if (type.equals("result") || type.equals("turn.completed")) complete = true;
            if (type.equals("stream_event")) {
                JSONObject part = event.getJSONObject("event").optJSONObject("delta");
                if (part != null) delta = part.optString("text");
            } else if (type.equals("result") && event.optBoolean("is_error")) {
                failure = event.optString("result", "沒有回答");
            } else if (type.equals("item.completed")) {
                JSONObject item = event.getJSONObject("item");
                if (item.optString("type").equals("agent_message")) delta = (answered ? "\n\n" : "") + item.optString("text");
            } else if (type.equals("turn.failed")) {
                failure = event.optJSONObject("error") == null ? "沒有回答" : event.getJSONObject("error").optString("message");
            } else if (type.equals("error")) {
                other = event.optString("message");
            }
            if (delta.isEmpty()) continue;
            answered = true;
            line(out, new JSONObject().put("text", delta));
        }
        String stopped = complete ? "" : timedOut.get() ? "想超過 " + (slot == deciding ? kDecideSec : kAskSec) / 60 + " 分鐘，先停下來了" : slot.get() != process ? "被另一個問題中斷了" : "";
        if (failure.isEmpty() && !answered) failure = other.isEmpty() ? "沒有回答，再問一次" : other;
        if (failure.isEmpty() && !complete) failure = "回答到一半斷掉了";
        if (!stopped.isEmpty()) {
            line(out, new JSONObject().put("error", stopped));
        } else if (!failure.isEmpty()) {
            boolean login = failure.matches("(?is).*(\\blog ?in\\b|not logged|authenticat|unauthorized|\\b401\\b|credential|api.?key|expired).*");
            boolean offline = failure.matches("(?is).*(error sending request|unable to connect|connection (error|refused|reset)|dns|enotfound|network).*");
            line(out, new JSONObject().put("setup", login || offline).put("login", login)
                    .put("error", login ? account.isCustom() ? account.service + " 不收現在的金鑰，可能過期了" : account.name + " 還沒登入，或登入過期了"
                            : offline ? "連不到 " + account.service + "：電腦要能上網（連著機器人的 Wi-Fi 時通常沒有網路）"
                            : account.name + "：" + failure));
        }
        line(out, new JSONObject().put("done", true));
    }

    /** 按了取消 */
    private static void cancel(HttpExchange exchange) throws IOException, JSONException {
        Process process = asking.getAndSet(null);
        if (process != null) kill(process);
        reply(exchange, 200, new JSONObject().put("ok", true));
    }

    /** 開一個新的命令視窗讓人自己登入 */
    private static void login(HttpExchange exchange) throws IOException, JSONException {
        JSONObject json = new JSONObject(new String(exchange.getRequestBody().readAllBytes(), StandardCharsets.UTF_8));
        boolean codex = json.getString("engine").equals("codex");
        String program = codex ? findCodex() : findClaude();
        if (program == null) {
            reply(exchange, 404, error("這台電腦沒有裝"));
            return;
        }
        // ! 登入會蓋掉 ~/.codex/auth.json 裡的金鑰；接別家的節點（例如學校的）時登入 ChatGPT 沒有用，只會把金鑰弄丟
        Account account = new Account(codex);
        if (account.isCustom()) {
            reply(exchange, 409, error("現在是用金鑰連 " + account.service + "，不用登入"));
            return;
        }
        List<String> command = new ArrayList<>(List.of("cmd", "/c", "start", "\"login\"", program));
        command.addAll(codex ? List.of("login") : List.of("auth", "login"));
        new ProcessBuilder(command).start();
        reply(exchange, 200, new JSONObject().put("ok", true));
    }

    /** 這個 AI 會用什麼帳號、連到哪裡 */
    private static Account account(boolean codex) {
        Account account = new Account(codex);
        account.checkSignedIn();
        return account;
    }

    /** 問 AI 用的帳號 */
    private static final class Account {
        final boolean codex;
        final String name, program;
        String model, service, how = "";      // service = 連到誰
        private boolean ownKey, signedIn;

        Account(boolean codex) {
            this.codex = codex;
            name = codex ? "Codex" : "Claude Code";
            program = codex ? findCodex() : findClaude();
            model = codex ? "" : kClaudeModel;
            service = codex ? "OpenAI" : "Anthropic";
            if (codex) readCodexConfig();
        }

        boolean isCustom() {
            return !service.equals("OpenAI") && !service.equals("Anthropic");
        }

        /** 只看得懂用得到的幾行：model、model_provider、[model_providers.名稱] 的 name 與 requires_openai_auth */
        private void readCodexConfig() {
            List<String> lines;
            try {
                lines = Files.readAllLines(codexHome().resolve("config.toml"));
            } catch (IOException e) {
                return;   // 沒有設定檔 = 全部用預設
            }
            Pattern pair = Pattern.compile("\\s*([\\w-]+)\\s*=\\s*(?:\"([^\"]*)\"|'([^']*)'|(\\w+)).*");
            String provider = "openai";
            for (int pass = 0; pass < 2; pass++) {
                String section = "";
                for (String text : lines) {
                    if (text.trim().startsWith("[")) {
                        section = text.trim().replaceAll("[\\[\\]\"']", "");
                        continue;
                    }
                    Matcher found = pair.matcher(text);
                    if (!found.matches()) continue;
                    String key = found.group(1), value = found.group(2) != null ? found.group(2) : found.group(3) != null ? found.group(3) : found.group(4);
                    if (pass == 0 && section.isEmpty()) {
                        if (key.equals("model")) model = value;
                        if (key.equals("model_provider")) provider = value;
                    } else if (pass == 1 && section.equals("model_providers." + provider)) {
                        if (key.equals("name")) service = value;
                        if (key.equals("requires_openai_auth")) ownKey = !value.equals("true");
                    }
                }
                if (pass == 0 && !provider.equals("openai")) {
                    service = provider;
                    ownKey = true;
                }
            }
        }

        private void checkSignedIn() {
            if (program == null) return;
            if (codex) {
                String text = run(10, program, "login", "status");
                boolean chatGpt = text.contains("ChatGPT"), key = text.toLowerCase().contains("api key");
                signedIn = ownKey || !text.contains("Not logged in") && (key || chatGpt && !isCustom());
                how = !signedIn ? "" : chatGpt && !ownKey ? "ChatGPT 帳號" : "API 金鑰";
            } else {
                String text = run(10, program, "auth", "status");
                try {
                    JSONObject json = new JSONObject(text.substring(Math.max(0, text.indexOf('{'))));
                    signedIn = json.optBoolean("loggedIn");
                    how = !signedIn ? "" : json.optString("authMethod").equals("claude.ai") ? "claude.ai 帳號" : "API 金鑰";
                } catch (JSONException e) {
                    signedIn = false;
                }
            }
        }

        JSONObject toJson() throws JSONException {
            return new JSONObject().put("ok", true).put("installed", program != null).put("signedIn", signedIn).put("how", how)
                    .put("model", model).put("service", service).put("custom", isCustom()).put("program", program == null ? "" : program)
                    .put("config", codex ? codexHome().resolve("config.toml").toString() : "");
        }
    }

    private static Path codexHome() {
        String home = System.getenv("CODEX_HOME");
        return home == null || home.isBlank() ? Path.of(System.getProperty("user.home"), ".codex") : Path.of(home);
    }

    private static String findClaude() {
        String home = System.getProperty("user.home"), appData = System.getenv("APPDATA");
        return firstFile(home + "\\.local\\bin\\claude.exe", onPath("claude.exe"), onPath("claude.cmd"),
                appData + "\\npm\\claude.cmd");
    }

    private static String findCodex() {
        String newest = null;
        Path folder = Path.of(System.getenv("LOCALAPPDATA"), "OpenAI", "Codex", "bin");
        if (Files.isDirectory(folder)) {
            try (Stream<Path> versions = Files.list(folder)) {
                newest = versions.map(p -> p.resolve("codex.exe").toFile()).filter(File::isFile)
                        .max(Comparator.comparingLong(File::lastModified)).map(File::getPath).orElse(null);
            } catch (IOException e) {
            }
        }
        return firstFile(onPath("codex.exe"), newest, onPath("codex.cmd"), System.getenv("APPDATA") + "\\npm\\codex.cmd");
    }

    // =====================================================================
    // 7. 工具方法
    // =====================================================================

    private static String firstFile(String... paths) {
        for (String path : paths) if (path != null && new File(path).isFile()) return path;
        return null;
    }

    private static String onPath(String file) {
        for (String folder : System.getenv("PATH").split(File.pathSeparator)) {
            File found = new File(folder, file);
            if (found.isFile()) return found.getPath();
        }
        return null;
    }

    /** 執行一個指令，回傳它印的字 */
    private static String run(int limitSec, String... command) {
        try {
            Path log = Files.createTempFile("swerve-adb", ".txt");
            // ! 輸出寫到檔案，不能用管線：adb 會留一個背景程式，用管線會一直等不到結束
            Process process = new ProcessBuilder(command).redirectErrorStream(true).redirectOutput(log.toFile()).start();
            process.getOutputStream().close();
            if (!process.waitFor(limitSec, TimeUnit.SECONDS)) kill(process);
            String text = Files.readString(log);
            try {
                Files.deleteIfExists(log);
            } catch (IOException e) {
                log.toFile().deleteOnExit();
            }
            return text;
        } catch (IOException e) {
            return "";
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return "";
        }
    }

    /** 連它開的程式一起關 */
    private static void kill(Process process) {
        process.descendants().forEach(ProcessHandle::destroyForcibly);
        process.destroyForcibly();
    }

    private static JSONObject error(String text) {
        try {
            return new JSONObject().put("ok", false).put("error", text);
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    private static void reply(HttpExchange exchange, int code, JSONObject json) throws IOException {
        byte[] bytes = json.toString().getBytes(StandardCharsets.UTF_8);
        exchange.getResponseHeaders().set("Content-Type", "application/json; charset=utf-8");
        exchange.getResponseHeaders().set("Cache-Control", "no-store");
        exchange.sendResponseHeaders(code, bytes.length);
        exchange.getResponseBody().write(bytes);
    }

    private static void line(OutputStream out, JSONObject json) throws IOException {
        out.write((json + "\n").getBytes(StandardCharsets.UTF_8));
        out.flush();
    }
}
