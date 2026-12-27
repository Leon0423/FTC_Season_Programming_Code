package org.firstinspires.ftc.teamcode.arch.op;

import android.content.Context;

import com.bylazar.gamepad.GamepadManager;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;

import java.io.IOException;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.Enumeration;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;

import dalvik.system.BaseDexClassLoader;
import dalvik.system.DexFile;

/**
 * 比賽用 OpMode 的共同底層：Swerve_TeleOp、Swerve_PoseAuto、Swerve_Autonomous 都繼承它
 *
 * 它幫你做的事（子類別不用再寫）：
 *   - 每圈最前面清一次 bulk cache：全部機構共用同一次感測器讀取，loop 才快
 *   - 畫面每 0.1 s 更新一次，最後一行顯示迴圈時間；太慢時會寫出是哪個機構拖慢的
 *   - 手把同時接受 Driver Station 與 Panels 網頁
 *   - 依序執行掛上來的機構（OpBehavior）
 *
 * 執行順序（固定，不會變來變去）：
 *   INIT  全域機構 → OpMode.Init() → OpMode 的機構（照 RegisterBehavior 的順序）
 *   每圈  OpMode.Loop() → OpMode 的機構 → 全域機構
 *   STOP  OpMode 的機構 → OpMode.Stop() → 全域機構；有一個出錯，其他的還是會停
 *   出錯  任何一處丟例外，也會先跑完 STOP 再把錯誤顯示在 Driver Station
 *
 * ! 不要覆寫 init / start / loop / stop（小寫開頭），要寫的是 Init / Start / Loop / Stop
 * * 按 INIT 之後、按 START 之前也要每圈做事，就寫 InitLoop()（不用可以不寫）
 *
 * 新增機構的寫法與注意事項：見 OpBehavior
 *
 * * 迴圈要維持在 40 ms 以下（目標 10 ~ 20 ms）：到 60 ms 輪子就會一直來回擺，
 * * 某一圈卡 0.2 s 輪子會轉過頭約 50°。畫面最後一行會寫最慢的一圈與是哪個機構
 *
 * 檔案分區：
 *   1. 全域機構（所有 OpMode 共用）
 *   2. 欄位
 *   3. 子類別要寫的方法
 *   4. Bulk read、硬體警告、手把
 *   5. 生命週期：init / init_loop / start / loop / stop
 *   6. 迴圈時間
 *   7. 掛上 / 移除機構
 */
public abstract class OpObject extends OpMode {
    private static final String TAG = "OpObject";
    private static final long TELEMETRY_INTERVAL_NANOS = 100_000_000L; // 10 Hz

    // =====================================================================
    // 1. 全域機構（所有 OpMode 共用）
    // =====================================================================

    private static final LinkedHashSet<OpBehavior> s_globalBehaviors = new LinkedHashSet<>();
    private static OpBehavior[] s_globalArray = new OpBehavior[0];
    private static OpObject s_current = null;
    private static boolean s_scanned = false;
    private static int s_initCount = 0;   // 按過幾次 INIT
    private static final HashMap<OpBehavior, Integer> s_registeredAt = new HashMap<>();   // 第幾次 INIT 掛上的；0 = 不在 OpMode 裡掛的

    /**
     * 掛上「手動和自動全部都要跑」的機構，寫在機構類別的 static 區塊，範例見 OpBehavior 第 8 點
     * ! 要在 INIT 完成前掛：之後才掛的不會執行 Init()、Loop()，那種情況請用 RegisterBehavior()
     */
    public static void RegisterGlobalBehavior(OpBehavior behavior) {
        if (behavior == null || s_globalBehaviors.contains(behavior)) {
            return;
        }
        // ! 寫在 OpMode 的 Init() 裡的話，每按一次 INIT 都會 new 一個新的：
        // ! 上一次 INIT 留下的同類別機構要先移除，不然兩份會搶同一顆馬達
        if (s_current != null) {
            for (OpBehavior old : s_globalArray) {
                int registeredAt = s_registeredAt.get(old);
                if (old.getClass() == behavior.getClass() && registeredAt != 0 && registeredAt != s_initCount) {
                    s_current.UnregisterGlobalBehavior(old);
                }
            }
        }
        s_globalBehaviors.add(behavior);
        s_registeredAt.put(behavior, s_current == null ? 0 : s_initCount);
        s_globalArray = s_globalBehaviors.toArray(new OpBehavior[0]);
    }

    /** 移除全域機構：會先執行它的 Stop() */
    public final void UnregisterGlobalBehavior(OpBehavior behavior) {
        if (behavior == null || !s_globalBehaviors.remove(behavior)) {
            return;
        }
        s_registeredAt.remove(behavior);
        s_globalArray = s_globalBehaviors.toArray(new OpBehavior[0]);
        detach(behavior);
    }

    static {
        scanGlobalBehaviors();
    }

    private static synchronized void scanGlobalBehaviors() {
        if (s_scanned) {
            return;
        }
        s_scanned = true;

        ClassLoader classLoader = OpObject.class.getClassLoader();
        if (classLoader == null) {
            Context context = AppUtil.getDefContext();
            if (context != null) {
                classLoader = context.getClassLoader();
            }
        }
        if (classLoader == null) {
            return;
        }

        // 支援 MultiDex 與 SlothClassLoader：從 BaseDexClassLoader 的 pathList 取得所有已載入的 DexFile
        List<DexFile> loadedDexFiles = collectLoadedDexFiles(classLoader);
        if (!loadedDexFiles.isEmpty()) {
            for (DexFile df : loadedDexFiles) {
                scanDexFile(df, classLoader);
            }
            return;
        }

        // Fallback：若無法透過反射取得 dexElements，退回掃描主 APK
        try {
            Context context = AppUtil.getDefContext();
            if (context != null) {
                DexFile df = new DexFile(context.getPackageCodePath());
                try {
                    scanDexFile(df, classLoader);
                } finally {
                    df.close();
                }
            }
        } catch (IOException e) {
            RobotLog.ee(TAG, e, "Failed to scan DexFile for global OpBehaviors");
        }
    }

    private static List<DexFile> collectLoadedDexFiles(ClassLoader startLoader) {
        List<DexFile> result = new ArrayList<>();
        HashSet<DexFile> seen = new HashSet<>();

        for (ClassLoader cl = startLoader; cl != null; cl = cl.getParent()) {
            if (!(cl instanceof BaseDexClassLoader)) {
                continue;
            }
            try {
                Field pathListField = BaseDexClassLoader.class.getDeclaredField("pathList");
                pathListField.setAccessible(true);
                Object pathList = pathListField.get(cl);
                if (pathList == null) {
                    continue;
                }

                Field dexElementsField = pathList.getClass().getDeclaredField("dexElements");
                dexElementsField.setAccessible(true);
                Object[] dexElements = (Object[]) dexElementsField.get(pathList);
                if (dexElements == null) {
                    continue;
                }

                for (Object element : dexElements) {
                    if (element == null) {
                        continue;
                    }
                    Field dexFileField = element.getClass().getDeclaredField("dexFile");
                    dexFileField.setAccessible(true);
                    Object dexFileObj = dexFileField.get(element);
                    if (dexFileObj instanceof DexFile) {
                        DexFile df = (DexFile) dexFileObj;
                        if (seen.add(df)) {
                            result.add(df);
                        }
                    }
                }
            } catch (Throwable t) {
                RobotLog.ww(TAG, t, "Failed to inspect BaseDexClassLoader");
            }
        }
        return result;
    }

    private static void scanDexFile(DexFile df, ClassLoader classLoader) {
        Enumeration<String> iter = df.entries();
        if (iter == null) {
            return;
        }
        while (iter.hasMoreElements()) {
            String className = iter.nextElement();
            // 只掃描 teamcode 套件底下的類別，並跳過內部類別 (名稱含 $)
            if (!className.startsWith("org.firstinspires.ftc.teamcode") || className.contains("$")) {
                continue;
            }

            try {
                // 1. 先載入類別結構但不執行 static 區塊 (initialize = false)
                Class<?> clazz = Class.forName(className, false, classLoader);

                // 2. 檢查是否為 OpBehavior 的具體子類別（排除抽象類別與接口）
                if (OpBehavior.class.isAssignableFrom(clazz)
                        && !java.lang.reflect.Modifier.isAbstract(clazz.getModifiers())) {
                    // 3. 正式初始化該類別 (initialize = true)，觸發其 static { RegisterGlobalBehavior(...); }
                    Class.forName(className, true, classLoader);
                }
            } catch (Throwable t) {
                // 用 Throwable：一個類別載入失敗，不能讓整個 App 崩潰；但要留紀錄，不然機構會無聲消失
                RobotLog.ee(TAG, t, "全域機構載入失敗：" + className);
            }
        }
    }

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    // * 用 LinkedHashSet：機構照掛上的順序執行。HashSet 的順序每次開機都可能不同，問題會時有時無
    private final LinkedHashSet<OpBehavior> m_behaviors = new LinkedHashSet<>();
    private final HashSet<OpBehavior> m_initializedBehaviors = new HashSet<>();
    private OpBehavior[] m_localArray = new OpBehavior[0];
    private LynxModule[] m_hubs = new LynxModule[0];
    private final HashSet<String> m_reportedWarnings = new HashSet<>();   // 報過的硬體警告，同一句只報一次
    private boolean m_initDone = false;      // true = init() 跑完，之後才掛上的機構要立刻 Init
    private boolean m_started = false;       // true = start() 跑完，之後才掛上的機構也要立刻 Start
    private boolean m_stopped = false;       // true = 已經停過，不重複停

    /**
     * 手把：Driver Station 與 Panels 網頁合併後的結果，子類別與機構都用這兩個
     * ! 故意跟 OpMode 的 gamepad1 / gamepad2 同名，蓋掉原本的：SDK 的另一條執行緒每圈都會把原本那兩個
     * ! 換成它自己的物件。如果共用同一個變數，按一次鍵會被兩個物件各算一次（切過去又切回來、一次跳兩格）
     */
    public final Gamepad gamepad1 = new Gamepad();
    public final Gamepad gamepad2 = new Gamepad();
    private long m_lastTelemetryNanos = 0L;
    private long m_lastLoopNanos = 0L;
    private double m_loopMs = 0.0;
    private double m_avgLoopMs = 0.0;
    private double m_maxLoopMs = 0.0;
    private static final long kMaxLoopWindowNanos = 2_000_000_000L;   // 「最慢」只看最近 2 秒
    private long m_maxLoopResetNanos = 0L;
    private String m_topBehaviorName = "--";   // 這一圈花最久的機構
    private long m_topBehaviorNanos = 0L;      // 它花了多久
    private String m_maxLoopName = "--";       // 最慢的那一圈，花最久的機構

    // =====================================================================
    // 3. 子類別要寫的方法
    // =====================================================================

    public abstract void Init();
    public abstract void Start();
    public abstract void Loop();
    public abstract void Stop();

    /** 按 INIT 之後、按 START 之前每圈執行；不需要就不用寫 */
    public void InitLoop() {
    }

    // =====================================================================
    // 4. Bulk read、硬體警告、手把
    // =====================================================================

    private void initBulkCaching() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        m_hubs = hubs.toArray(new LynxModule[0]);
        setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        clearBulkCaches();
    }

    /**
     * MANUAL = 一圈只讀一次，由本類別負責清快取（開車時用，最快）
     * AUTO   = 重複讀同一個感測器就會重新讀（INIT 與 STOP 用，才不會一直讀到舊值）
     */
    private void setBulkCachingMode(LynxModule.BulkCachingMode mode) {
        for (int i = 0; i < m_hubs.length; i++) {
            m_hubs[i].setBulkCachingMode(mode);
        }
    }

    private void clearBulkCaches() {
        for (int i = 0; i < m_hubs.length; i++) {
            m_hubs[i].clearBulkCache();
        }
    }

    /**
     * 機構找不到硬體時呼叫：警告會固定顯示在 Driver Station 最上方，直到下一次按 INIT
     * * 不用 telemetry：畫面每 0.1 s 會清掉重畫，警告一閃就不見
     */
    public final void reportHardwareWarning(String subsystem, String message) {
        String line = "[HW WARN] " + subsystem + ": " + message;
        // * 同一句只報一次：寫在 Loop() 裡每圈呼叫，警告會越接越長，最後送不出去
        if (!m_reportedWarnings.add(line)) {
            return;
        }
        RobotLog.ww(TAG, line);
        RobotLog.addGlobalWarningMessage(line);
        try {
            TelemetryManager pt = PanelsTelemetry.INSTANCE.getTelemetry();
            if (pt != null) {
                pt.addLine(line);
                pt.update();
            }
        } catch (Throwable ignored) {
        }
    }

    private static void syncMergedGamepad(Gamepad target, Gamepad sdkGamepad, GamepadManager panelsMgr) {
        if (sdkGamepad == null) {
            return;
        }
        Gamepad combined = panelsMgr.asCombinedFTCGamepad(sdkGamepad);
        combined.start = combined.options || sdkGamepad.start;
        // Panels 合併時漏掉的：手把種類與觸控板
        combined.type = sdkGamepad.type;
        combined.touchpad_finger_1 = sdkGamepad.touchpad_finger_1;
        combined.touchpad_finger_2 = sdkGamepad.touchpad_finger_2;
        combined.touchpad_finger_1_x = sdkGamepad.touchpad_finger_1_x;
        combined.touchpad_finger_1_y = sdkGamepad.touchpad_finger_1_y;
        combined.touchpad_finger_2_x = sdkGamepad.touchpad_finger_2_x;
        combined.touchpad_finger_2_y = sdkGamepad.touchpad_finger_2_y;
        target.copy(combined);
    }

    /** 每圈最前面更新一次：SDK 的手把（super.gamepad1）＋ Panels 網頁手把 → gamepad1 */
    private void refreshMergedGamepads() {
        syncMergedGamepad(gamepad1, super.gamepad1, PanelsGamepad.INSTANCE.getFirstManager());
        syncMergedGamepad(gamepad2, super.gamepad2, PanelsGamepad.INSTANCE.getSecondManager());
    }

    /**
     * 忘記之前按過的鍵，按 START 時用
     * ! 不能只呼叫 resetEdgeDetection()：它也會忘記「現在正按著」，按住不放的鍵會被當成剛按下
     */
    private void forgetPresses() {
        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();
        refreshMergedGamepads();   // 重新記住現在按著哪些鍵，再把它們的「剛按下」讀掉
        for (Gamepad g : new Gamepad[]{gamepad1, gamepad2}) {
            g.aWasPressed(); g.bWasPressed(); g.xWasPressed(); g.yWasPressed();
            g.crossWasPressed(); g.circleWasPressed(); g.squareWasPressed(); g.triangleWasPressed();
            g.dpadUpWasPressed(); g.dpadDownWasPressed(); g.dpadLeftWasPressed(); g.dpadRightWasPressed();
            g.leftBumperWasPressed(); g.rightBumperWasPressed(); g.leftTriggerWasPressed(); g.rightTriggerWasPressed();
            g.leftStickButtonWasPressed(); g.rightStickButtonWasPressed(); g.touchpadWasPressed();
            g.startWasPressed(); g.backWasPressed(); g.guideWasPressed();
            g.optionsWasPressed(); g.shareWasPressed(); g.psWasPressed();
        }
    }

    /** 震動與燈光：SDK 只會送出它自己那兩個手把的，所以共用同一份佇列 */
    private void shareGamepadEffects() {
        if (super.gamepad1 != null) {
            gamepad1.rumbleQueue = super.gamepad1.rumbleQueue;
            gamepad1.ledQueue = super.gamepad1.ledQueue;
        }
        if (super.gamepad2 != null) {
            gamepad2.rumbleQueue = super.gamepad2.rumbleQueue;
            gamepad2.ledQueue = super.gamepad2.ledQueue;
        }
        gamepad1.setUserForEffects((byte) 1);
        gamepad2.setUserForEffects((byte) 2);
    }

    // =====================================================================
    // 5. 生命週期
    // =====================================================================

    // * init / init_loop / start / loop 都包一層 runOrStop：SDK 在程式出錯後不會呼叫 stop()，要自己停，
    // * 不然全域機構、背景執行緒會帶著做到一半的狀態進下一個 OpMode

    @Override
    public final void init() {
        runOrStop(this::initOnce);
    }

    @Override
    public final void init_loop() {
        runOrStop(this::initLoopOnce);
    }

    @Override
    public final void start() {
        runOrStop(this::startOnce);
    }

    @Override
    public final void loop() {
        runOrStop(this::loopOnce);
    }

    private void runOrStop(Runnable body) {
        try {
            body.run();
        } catch (RuntimeException | Error e) {
            stop();
            throw e;   // 照樣往外丟，Driver Station 才看得到錯在哪一行
        }
    }

    // 5-1 INIT
    private void initOnce() {
        scanGlobalBehaviors();
        s_current = this;
        s_initCount++;
        m_reportedWarnings.clear();
        m_behaviors.clear();
        m_localArray = new OpBehavior[0];
        m_initializedBehaviors.clear();
        m_initDone = m_started = m_stopped = false;

        shareGamepadEffects();
        refreshMergedGamepads();
        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();

        initBulkCaching();

        // Telemetry 降頻至 10 Hz，避免每個 loop 序列化與傳輸拖慢控制迴圈
        telemetry.setMsTransmissionInterval(100);
        telemetry.setAutoClear(false);
        m_lastTelemetryNanos = 0L;
        Debug.setLogCycle(true);

        // 1. 綁定所有全域子系統
        OpBehavior[] globals = s_globalArray;
        for (int i = 0; i < globals.length; i++) {
            globals[i].m_object = this;
        }

        // 2. 初始化所有全域子系統
        for (int i = 0; i < globals.length; i++) {
            initBehavior(globals[i]);
        }

        // 3. 初始化 OpMode
        try {
            Init();
        } catch (RuntimeException e) {
            reportHardwareWarning(getClass().getSimpleName(), "Init 發生例外：" + e.getMessage());
            throw e;
        }

        // 4. 初始化區域 Behavior 與在 Init() 期間才載入的全域子系統
        globals = s_globalArray;
        for (int i = 0; i < globals.length; i++) {
            globals[i].m_object = this;
            initBehavior(globals[i]);
        }
        // * 每次都重讀 m_localArray：機構在自己的 Init() 裡再掛別的機構，也會接著被 Init
        for (int i = 0; i < m_localArray.length; i++) {
            initBehavior(m_localArray[i]);
        }
        m_initDone = true;

        // 5. INIT 全部做完才改成 MANUAL（建立底盤時也會改成 AUTO，所以要放最後）
        setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
    }

    /** 執行一個機構的 Init()，每個只做一次；出錯時先寫清楚是哪個機構 */
    private void initBehavior(OpBehavior behavior) {
        if (!m_initializedBehaviors.add(behavior)) {
            return;
        }
        try {
            behavior.Init();
        } catch (RuntimeException e) {
            reportHardwareWarning(behavior.getClass().getSimpleName(), "Init 發生例外：" + e.getMessage());
            throw e;
        }
    }

    // 5-2 INIT 之後、START 之前
    private void initLoopOnce() {
        // ! MANUAL 模式不清快取就永遠讀到舊值；init 期間也要讀感測器（例如顯示起點位置），所以這裡也清
        clearBulkCaches();
        refreshMergedGamepads();
        InitLoop();
    }

    // 5-3 START
    private void startOnce() {
        clearBulkCaches();
        forgetPresses();   // INIT 期間按過、或現在還按著的鍵都不算，不然一按 START 就會切換視角
        m_lastTelemetryNanos = 0L;
        m_lastLoopNanos = 0L;
        m_loopMs = 0.0;
        m_avgLoopMs = 0.0;
        m_maxLoopMs = 0.0;
        Debug.setLogCycle(true);

        Start();
        for (int i = 0; i < m_localArray.length; i++) {
            m_localArray[i].Start();
        }
        OpBehavior[] globals = s_globalArray;
        for (int i = 0; i < globals.length; i++) {
            globals[i].Start();
        }
        m_started = true;
        // ! 機構在 Start() 才建立底盤的話也會改成 AUTO，同一圈重複讀取會多花時間，所以再設一次
        setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
    }

    // 5-4 每圈
    private void loopOnce() {
        // 每個 loop 最前面只清一次 bulk cache，後續所有感測器讀取共用同一次通訊
        clearBulkCaches();

        // 同步實體 DS 與 Panels 網頁的手把狀態
        refreshMergedGamepads();

        long now = System.nanoTime();
        if (m_lastLoopNanos != 0L) {
            m_loopMs = (now - m_lastLoopNanos) * 1e-6;
            m_avgLoopMs = (m_avgLoopMs == 0.0) ? m_loopMs : (m_avgLoopMs * 0.9 + m_loopMs * 0.1);
            if (m_loopMs > m_maxLoopMs) {
                m_maxLoopMs = m_loopMs;
                m_maxLoopName = m_topBehaviorName;   // 這時還是上一圈的紀錄，正好就是最慢的那一圈
            }
        }
        m_lastLoopNanos = now;

        boolean logCycle = (now - m_lastTelemetryNanos >= TELEMETRY_INTERVAL_NANOS);
        if (logCycle) {
            m_lastTelemetryNanos = now;
            telemetry.clear();
        }
        Debug.setLogCycle(logCycle);

        long t0 = System.nanoTime();
        Loop();
        m_topBehaviorNanos = System.nanoTime() - t0;
        m_topBehaviorName = "OpMode";
        loopBehaviors(m_localArray);
        loopBehaviors(s_globalArray);

        // 迴圈時間放在畫面最後一行；太慢（> 25 ms）才顯示是誰拖慢的
        if (logCycle && m_avgLoopMs > 0.0) {
            telemetry.addData("迴圈", "%.0f ms（最近 2 秒最慢 %.0f ms%s）", m_avgLoopMs, m_maxLoopMs,
                    m_maxLoopMs > 25.0 ? "，" + m_maxLoopName : "");
            if (now - m_maxLoopResetNanos > kMaxLoopWindowNanos) {
                m_maxLoopResetNanos = now;
                m_maxLoopMs = 0.0;
            }
        }
    }

    /** 依序執行機構的 Loop()，順便記住這一圈誰花最久 */
    private void loopBehaviors(OpBehavior[] behaviors) {
        for (int i = 0; i < behaviors.length; i++) {
            OpBehavior behavior = behaviors[i];
            if (behavior.m_object != this) {
                continue;   // 這一圈前面的機構剛把它移除
            }
            long startNanos = System.nanoTime();
            behavior.Loop();
            long tookNanos = System.nanoTime() - startNanos;
            if (tookNanos > m_topBehaviorNanos) {
                m_topBehaviorNanos = tookNanos;
                m_topBehaviorName = behavior.getClass().getSimpleName();
            }
        }
    }

    // 5-5 STOP
    @Override
    public final void stop() {
        if (m_stopped) {
            return;
        }
        m_stopped = true;
        Debug.setLogCycle(true);
        setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        // * 先停機構再停 OpMode：自動的 Stop() 會等車子停穩（最多 0.5 s），手臂、滾輪不能跟著多轉
        OpBehavior[] locals = m_localArray;
        for (int i = 0; i < locals.length; i++) {
            stopSafely(locals[i].getClass().getSimpleName(), locals[i]::Stop);
        }
        stopSafely(getClass().getSimpleName(), this::Stop);
        OpBehavior[] globals = s_globalArray;
        for (int i = 0; i < globals.length; i++) {
            stopSafely(globals[i].getClass().getSimpleName(), globals[i]::Stop);
            globals[i].m_object = null;
        }
        for (int i = 0; i < locals.length; i++) {
            locals[i].m_object = null;
        }
        m_behaviors.clear();
        m_localArray = new OpBehavior[0];
        m_initializedBehaviors.clear();
        m_hubs = new LynxModule[0];
        s_current = null;
    }

    /**
     * 停止一個機構；出錯只記錄，不往外丟
     * ! 往外丟的話，排在後面的機構（包含底盤）就不會停
     */
    private static void stopSafely(String name, Runnable stop) {
        try {
            stop.run();
        } catch (RuntimeException e) {
            RobotLog.ee(TAG, e, name + " 的 Stop() 發生例外");
        }
    }

    // =====================================================================
    // 6. 迴圈時間
    // =====================================================================

    public final double getLoopMs() {
        return m_loopMs;
    }

    public final double getAvgLoopMs() {
        return m_avgLoopMs;
    }

    public final double getMaxLoopMs() {
        return m_maxLoopMs;
    }

    public final double getLoopHz() {
        return (m_avgLoopMs > 0.0) ? (1000.0 / m_avgLoopMs) : 0.0;
    }

    public final void resetMaxLoopMs() {
        m_maxLoopMs = 0.0;
    }

    // =====================================================================
    // 7. 掛上 / 移除機構
    // =====================================================================

    /**
     * 掛上機構：在 OpMode 的 Init() 裡呼叫，之後每圈自動執行，順序 = 掛上的順序
     * ! 機構的 Init() 要等 OpMode 的 Init() 跑完才執行，所以掛上之後不能馬上命令它動作
     * * 開始之後才掛上也可以：會立刻補做 Init() 與 Start()
     */
    public final void RegisterBehavior(OpBehavior behavior) {
        if (behavior == null || s_globalBehaviors.contains(behavior)) {
            return;
        }
        behavior.m_object = this;
        if (m_behaviors.add(behavior)) {
            m_localArray = m_behaviors.toArray(new OpBehavior[0]);
            if (m_initDone) {
                initBehavior(behavior);
            }
            if (m_started) {
                behavior.Start();
            }
        }
    }

    /** 移除機構：會先執行它的 Stop()，所以不用自己關馬達 */
    public final void UnregisterBehavior(OpBehavior behavior) {
        if (behavior == null || !m_behaviors.remove(behavior)) {
            return;
        }
        m_localArray = m_behaviors.toArray(new OpBehavior[0]);
        detach(behavior);
    }

    /** Init 過的才需要 Stop；之後這個機構就不再執行 */
    private void detach(OpBehavior behavior) {
        if (m_initializedBehaviors.remove(behavior)) {
            stopSafely(behavior.getClass().getSimpleName(), behavior::Stop);
        }
        behavior.m_object = null;
    }
}
