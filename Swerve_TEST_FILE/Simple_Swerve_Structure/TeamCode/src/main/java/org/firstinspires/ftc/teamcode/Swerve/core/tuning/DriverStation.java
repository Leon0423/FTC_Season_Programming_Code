package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.eventloop.EventLoopManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.exception.RobotCoreException;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.robocol.Heartbeat;
import com.qualcomm.robotcore.robocol.RobocolDatagram;
import com.qualcomm.robotcore.robocol.TelemetryMessage;
import com.qualcomm.robotcore.robot.RobotState;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.robotcore.internal.network.NetworkConnectionHandler;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;
import org.firstinspires.ftc.robotcore.internal.opmode.TelemetryImpl;
import org.firstinspires.ftc.robotcore.internal.ui.GamepadUser;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.IOException;
import java.lang.reflect.Field;
import java.net.InetAddress;
import java.util.Map;
import java.util.TimeZone;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

/**
 * 調參網頁裡的 Driver Hub：在電腦上選 OpMode，按 INIT / START / STOP、用手把開「真的機器」
 *
 *   App 一打開就在背景等，不用先跑任何 OpMode；電腦的啟動中心（DesktopSim 的 Hub）會自己連過來
 *   真的 Driver Hub 可以同時連著：兩邊都能按 STOP
 *
 *   HTTP API：
 *     GET  /api/info               有哪些 OpMode
 *     POST /api/tick?now=毫秒      手把；回答是目前狀態。! 這就是心跳：太久沒送就停車
 *     POST /api/init?name=名稱、/api/start?name=名稱、/api/stop
 *     POST /api/leave              網頁關掉了：只停網頁自己啟動的，真的 Driver Hub 啟動的不動
 *
 * ! 這裡能讓車子動：連得到機器人 Wi-Fi 的電腦都能用，跟 Panels 一樣
 * ! 比賽時要用真的 Driver Hub
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 啟動 / 關閉
 *   3. HTTP 請求處理（HTTP 執行緒）
 *   4. INIT / START / STOP
 *   5. 手把與心跳
 *   6. 斷線保護
 *   7. OpMode 狀態與畫面文字（SDK 的執行緒）
 *   8. 工具方法
 */
public final class DriverStation implements OpModeManagerNotifier.Notifications {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private enum Phase { IDLE, INIT, RUNNING, STOPPING }

    // 1-1 常數
    private static final String TAG = "WebDriverStation";
    static final int kPort = 8100;                       // 8099 是 Swerve_Tuner 的網頁
    private static final double kReleaseSec = 0.5;       // 單位 s：這麼久沒收到網頁，搖桿當作放開
    private static final double kLostSec = 2.0;          // 單位 s：這麼久沒收到網頁，停掉它啟動的 OpMode
    private static final double kAutoSec = 30.0;         // 單位 s：自動時間到就停，跟模擬的 Driver Hub 一樣
    private static final long kWatchMs = 50;             // 單位 ms：多久檢查一次斷線

    // ! SDK 只用弱參考記住監聽者，這裡不留著會被回收
    private static DriverStation current;

    // 1-2 SDK
    private final OpModeManagerImpl manager;
    private final TunerHttpServer server = new TunerHttpServer(kPort, this::handle);
    private final ScheduledExecutorService background = Executors.newSingleThreadScheduledExecutor(task -> {
        Thread thread = new Thread(task, TAG);
        thread.setDaemon(true);
        return thread;
    });

    // 1-3 正在跑的 OpMode；! HTTP、SDK、背景三種執行緒都會改，全部要 synchronized (this)
    private Phase phase = Phase.IDLE;
    private String name = "";
    private boolean autonomous;
    private String mine = "";                            // 網頁按過 INIT 或 START 的那一個，網頁斷線就要停；"" = 沒有
    private long phaseNanos;
    private String error = "", notice = "";
    private volatile String text = "";                   // telemetry

    // 1-4 網頁
    private long lastTickNanos = System.nanoTime();
    private final boolean[] holding = new boolean[2];    // true = 上次送出的手把有按著東西

    private DriverStation(OpModeManagerImpl manager) {
        this.manager = manager;
    }

    // =====================================================================
    // 2. 啟動 / 關閉
    // =====================================================================

    /** SDK 每次建立（或重新啟動）機器人時呼叫 */
    @OnCreateEventLoop
    public static synchronized void attach(Context context, FtcEventLoop eventLoop) {
        DriverStation old = current;
        current = new DriverStation(eventLoop.getOpModeManager());
        current.open(old);
    }

    /** 在背景開：Android 不准在畫面的執行緒上用網路 */
    private void open(DriverStation old) {
        manager.registerListener(this);
        background.execute(() -> {
            if (old != null) old.close();   // ! 要先關舊的，不然 port 還被占著
            try {
                server.start();
            } catch (IOException e) {
                RobotLog.ee(TAG, e, "網頁的 Driver Hub 開不起來");
            }
        });
        background.scheduleWithFixedDelay(this::watch, kWatchMs, kWatchMs, TimeUnit.MILLISECONDS);
    }

    private void close() {
        manager.unregisterListener(this);
        server.stop();
        background.shutdownNow();
    }

    // =====================================================================
    // 3. HTTP 請求處理（HTTP 執行緒）
    // =====================================================================

    private TunerHttpServer.Response handle(String method, String path, Map<String, String> query, String body) throws Exception {
        if (method.equals("GET") && path.equals("/api/info")) return TunerHttpServer.Response.ok(infoJson().toString());
        if (!method.equals("POST")) return TunerHttpServer.Response.error(404, "沒有這個網址");
        try {
            switch (path) {
                case "/api/tick": tick(query.get("now"), body); break;
                case "/api/init": init(query.get("name")); break;
                case "/api/start": start(query.get("name")); break;
                case "/api/stop": stop(""); break;
                case "/api/leave": leave(); break;
                default: return TunerHttpServer.Response.error(404, "沒有這個網址");
            }
        } catch (IllegalStateException e) {
            return TunerHttpServer.Response.error(409, e.getMessage());
        }
        return TunerHttpServer.Response.ok(stateJson().toString());
    }

    private static JSONObject infoJson() throws JSONException {
        JSONArray list = new JSONArray();
        for (OpModeMeta meta : RegisteredOpModes.getInstance().getOpModes()) {
            if (meta.flavor == OpModeMeta.Flavor.SYSTEM) continue;
            list.put(new JSONObject().put("name", meta.name).put("auto", meta.flavor == OpModeMeta.Flavor.AUTONOMOUS));
        }
        return new JSONObject().put("ok", true).put("opModes", list);
    }

    private synchronized JSONObject stateJson() throws JSONException {
        // * SDK 的錯誤（例如 Robot Configuration 找不到裝置）也要看得到
        String shownError = error.isEmpty() ? RobotLog.getGlobalErrorMsg() : error;
        return new JSONObject().put("ok", true).put("phase", phase.name()).put("ready", phase == Phase.INIT).put("name", name)
                .put("sec", secondsSince(phaseNanos)).put("text", text).put("notice", notice).put("error", shownError)
                .put("warning", RobotLog.getGlobalWarningMessage().message);
    }

    // =====================================================================
    // 4. INIT / START / STOP
    // =====================================================================

    // * 用的是 SDK 收到真的 Driver Hub 指令時呼叫的同一組方法，它們可以從任何執行緒呼叫

    private synchronized void init(String wanted) {
        if (phase != Phase.IDLE) throw new IllegalStateException("先按 STOP，才能 INIT 另一個");
        if (manager.getRobotState() != RobotState.RUNNING) {
            throw new IllegalStateException("機器還沒準備好：" + RobotLog.getGlobalErrorMsg());
        }
        if (wanted == null || RegisteredOpModes.getInstance().getOpModeMetadata(wanted) == null) {
            throw new IllegalArgumentException("沒有這個 OpMode");
        }
        takeControl(wanted);
        error = notice = "";
        manager.initOpMode(wanted);
    }

    /** ! 要對名稱：Wi-Fi 慢的時候，按下去的瞬間機器上可能已經換成別的 OpMode，或已經 STOP 了 */
    private synchronized void start(String wanted) {
        if (phase != Phase.INIT || !name.equals(wanted)) throw new IllegalStateException("先按 INIT，再按 START");
        takeControl(wanted);
        manager.startActiveOpMode();
    }

    /** STOP 一律送出：INIT 剛按、SDK 還沒開始處理時也要停得掉 */
    private synchronized void stop(String reason) {
        manager.initOpMode(OpModeManager.DEFAULT_OP_MODE_NAME);
        mine = "";
        if (phase != Phase.INIT && phase != Phase.RUNNING) return;
        setPhase(Phase.STOPPING);
        notice = reason;
    }

    private synchronized void leave() {
        if (!mine.isEmpty()) stop("網頁關掉了，已停止");
    }

    private void takeControl(String wanted) {
        mine = wanted;
        lastTickNanos = System.nanoTime();
    }

    private void setPhase(Phase next) {
        phase = next;
        phaseNanos = System.nanoTime();
    }

    // =====================================================================
    // 5. 手把與心跳
    // =====================================================================

    /** 兩支手把：leftX,leftY,rightX,rightY,LT,RT,按鍵，中間用「;」隔開；空的 = 沒人在用手把 */
    private synchronized void tick(String now, String body) throws RobotCoreException, ReflectiveOperationException {
        Gamepad[] pads = new Gamepad[2];
        String[] texts = body.trim().split(";");
        // * 兩支都看得懂才送，不會只更新一半
        for (int i = 0; i < pads.length && i < texts.length; i++) {
            if (!texts[i].isEmpty()) pads[i] = parsePad(texts[i], GamepadUser.from(i + 1));
        }
        lastTickNanos = System.nanoTime();
        EventLoopManager events = eventLoopManager();
        if (events == null) return;   // 機器還在啟動
        wakeEventLoop(events, now);
        for (int i = 0; i < pads.length; i++) {
            if (pads[i] != null) sendPad(events, i, pads[i], texts[i].matches(".*[1-9].*"));
        }
    }

    /** ! 沒按東西時只送一次「放開」：一直送會蓋掉接在真的 Driver Hub 上的手把 */
    private void sendPad(EventLoopManager events, int index, Gamepad pad, boolean pressed) throws RobotCoreException {
        if (!pressed && !holding[index]) return;
        events.gamepadEvent(new RobocolDatagram(pad, InetAddress.getLoopbackAddress()));
        holding[index] = pressed;
    }

    /**
     * ! 沒有真的 Driver Hub 連著時，SDK 每圈會多等 0.5 s，手把和 STOP 都會慢半拍；收到一次心跳就恢復正常
     * 心跳帶著電腦的時間：SDK 會用它校正 Control Hub 的時鐘，跟真的 Driver Hub 一樣
     */
    private static void wakeEventLoop(EventLoopManager events, String now) throws RobotCoreException {
        if (now == null || NetworkConnectionHandler.getInstance().isPeerConnected()) return;
        Heartbeat heartbeat = new Heartbeat();
        heartbeat.t0 = Long.parseLong(now);
        heartbeat.setTimeZoneId(TimeZone.getDefault().getID());
        events.heartbeatEvent(new RobocolDatagram(heartbeat, InetAddress.getLoopbackAddress()));
    }

    private static Gamepad parsePad(String line, GamepadUser user) {
        String[] parts = line.split(",");
        if (parts.length != 7) throw new IllegalArgumentException("手把資料要 7 個數字");
        float[] v = new float[6];
        for (int i = 0; i < v.length; i++) {
            v[i] = Float.parseFloat(parts[i]);
            if (Float.isNaN(v[i])) throw new IllegalArgumentException("手把資料不是數字");
            v[i] = Range.clip(v[i], i < 4 ? -1f : 0f, 1f);
        }
        int buttons = Integer.parseInt(parts[6]);
        Gamepad pad = new Gamepad();
        pad.setUser(user);
        pad.setGamepadId(user.id);
        pad.left_stick_x = v[0];
        pad.left_stick_y = v[1];
        pad.right_stick_x = v[2];
        pad.right_stick_y = v[3];
        pad.left_trigger = v[4];
        pad.right_trigger = v[5];
        // * 順序跟瀏覽器的手把按鍵一樣（6、7 是 LT、RT，上面已經有了）
        pad.a = (buttons & 1) != 0;
        pad.b = (buttons & 1 << 1) != 0;
        pad.x = (buttons & 1 << 2) != 0;
        pad.y = (buttons & 1 << 3) != 0;
        pad.left_bumper = (buttons & 1 << 4) != 0;
        pad.right_bumper = (buttons & 1 << 5) != 0;
        pad.back = (buttons & 1 << 8) != 0;
        pad.start = (buttons & 1 << 9) != 0;
        pad.left_stick_button = (buttons & 1 << 10) != 0;
        pad.right_stick_button = (buttons & 1 << 11) != 0;
        pad.dpad_up = (buttons & 1 << 12) != 0;
        pad.dpad_down = (buttons & 1 << 13) != 0;
        pad.dpad_left = (buttons & 1 << 14) != 0;
        pad.dpad_right = (buttons & 1 << 15) != 0;
        pad.guide = (buttons & 1 << 16) != 0;
        return pad;
    }

    // =====================================================================
    // 6. 斷線保護
    // =====================================================================

    /** ! 例外不可以往外丟：丟出去之後排程就不會再執行，等於沒有保護 */
    private synchronized void watch() {
        try {
            double silentSec = secondsSince(lastTickNanos);
            boolean active = mine.equals(name) && (phase == Phase.INIT || phase == Phase.RUNNING);
            if (active && silentSec > kLostSec) {
                stop("網頁斷線超過 " + (int) kLostSec + " 秒，已停止");
            } else if (active && autonomous && phase == Phase.RUNNING && secondsSince(phaseNanos) > kAutoSec) {
                stop("自動 " + (int) kAutoSec + " 秒到，已停止");
            }
            EventLoopManager events = eventLoopManager();
            for (int i = 0; i < holding.length && events != null; i++) {
                if (holding[i] && silentSec > kReleaseSec) sendPad(events, i, parsePad("0,0,0,0,0,0,0", GamepadUser.from(i + 1)), false);
            }
        } catch (Exception e) {
            RobotLog.ee(TAG, e, "斷線保護出錯");
        }
    }

    // =====================================================================
    // 7. OpMode 狀態與畫面文字（SDK 的執行緒）
    // =====================================================================

    // * 真的 Driver Hub 啟動的 OpMode 也會走到這裡，網頁上一樣看得到

    @Override
    public synchronized void onOpModePreInit(OpMode opMode) {
        if (isStopRobot(opMode)) {
            setPhase(Phase.IDLE);
            return;
        }
        name = manager.getActiveOpModeName();
        OpModeMeta meta = RegisteredOpModes.getInstance().getOpModeMetadata(name);
        autonomous = meta != null && meta.flavor == OpModeMeta.Flavor.AUTONOMOUS;
        error = notice = text = "";
        // * 換成會多抄一份給網頁的 Telemetry；真的 Driver Hub 照樣收得到
        if (opMode.telemetry.getClass() == TelemetryImpl.class) opMode.telemetry = new CopiedTelemetry(opMode);
        setPhase(Phase.INIT);
    }

    @Override
    public synchronized void onOpModePreStart(OpMode opMode) {
        if (!isStopRobot(opMode)) setPhase(Phase.RUNNING);
    }

    @Override
    public synchronized void onOpModePostStop(OpMode opMode) {
        if (isStopRobot(opMode)) return;
        Throwable thrown = thrownBy(opMode);
        if (thrown != null) error = describe(thrown);
        mine = "";
        setPhase(Phase.IDLE);
    }

    /** 沒有在跑程式時，SDK 自己會跑一個讓車子停著的 OpMode */
    private static boolean isStopRobot(OpMode opMode) {
        return opMode instanceof OpModeManagerImpl.DefaultOpMode;
    }

    private final class CopiedTelemetry extends TelemetryImpl {
        CopiedTelemetry(OpMode opMode) {
            super(opMode);
        }

        @Override
        protected void saveToTransmitter(boolean recompose, TelemetryMessage transmitter) {
            super.saveToTransmitter(recompose, transmitter);
            text = String.join("\n", transmitter.getDataStrings().values());
        }
    }

    // =====================================================================
    // 8. 工具方法
    // =====================================================================

    private static double secondsSince(long nanos) {
        return (System.nanoTime() - nanos) / 1e9;
    }

    /** SDK 沒有公開它；機器還在啟動時是 null */
    private EventLoopManager eventLoopManager() throws ReflectiveOperationException {
        Field field = OpModeManagerImpl.class.getDeclaredField("eventLoopManager");
        field.setAccessible(true);
        return (EventLoopManager) field.get(manager);
    }

    /** OpMode 丟出來的錯誤（SDK 沒有公開）；沒有就是 null */
    private static Throwable thrownBy(OpMode opMode) {
        try {
            for (String fieldName : new String[]{"exception", "noClassDefFoundError"}) {
                Field field = OpMode.class.getSuperclass().getDeclaredField(fieldName);
                field.setAccessible(true);
                Throwable thrown = (Throwable) field.get(opMode);
                if (thrown != null) return thrown;
            }
        } catch (ReflectiveOperationException e) {
            RobotLog.ee(TAG, e, "讀不到 OpMode 的錯誤");
        }
        return null;
    }

    /** 錯誤訊息 + 出錯的是 TeamCode 哪一行 */
    private static String describe(Throwable thrown) {
        for (StackTraceElement line : thrown.getStackTrace()) {
            if (line.getClassName().startsWith("org.firstinspires.ftc.teamcode")) {
                return thrown + "（" + line.getFileName() + " 第 " + line.getLineNumber() + " 行）";
            }
        }
        return thrown.toString();
    }
}
