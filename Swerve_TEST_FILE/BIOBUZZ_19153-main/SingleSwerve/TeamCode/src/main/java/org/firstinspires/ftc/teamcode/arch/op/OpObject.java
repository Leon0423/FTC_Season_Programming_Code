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
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;

import dalvik.system.BaseDexClassLoader;
import dalvik.system.DexFile;

public abstract class OpObject extends OpMode {
    private static final String TAG = "OpObject";
    private static final long TELEMETRY_INTERVAL_NANOS = 100_000_000L; // 10 Hz

    /*-------------------------------------------------------------
     * Static logic
     * -------------------------------------------------------------*/
    private static final LinkedHashSet<OpBehavior> s_globalBehaviors = new LinkedHashSet<>();
    private static OpBehavior[] s_globalArray = new OpBehavior[0];
    private static OpObject s_current = null;
    private static boolean s_scanned = false;

    public static void RegisterGlobalBehavior(OpBehavior behavior) {
        if (behavior != null && s_globalBehaviors.add(behavior)) {
            s_globalArray = s_globalBehaviors.toArray(new OpBehavior[0]);
        }
    }

    public final void UnregisterGlobalBehavior(OpBehavior behavior) {
        if (behavior != null && behavior.m_object == this) {
            if (s_globalBehaviors.remove(behavior)) {
                s_globalArray = s_globalBehaviors.toArray(new OpBehavior[0]);
            }
            behavior.m_object = null;
        }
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
            } catch (Throwable ignored) {
                // 使用 Throwable 避免因為單一類別載入錯誤 (Error/Exception) 導致整個 App 崩潰
            }
        }
    }

    /*-------------------------------------------------------------
     * Instance logic
     * -------------------------------------------------------------*/
    private final HashSet<OpBehavior> m_behaviors = new HashSet<>();
    private final HashSet<OpBehavior> m_initializedBehaviors = new HashSet<>();
    private OpBehavior[] m_localArray = new OpBehavior[0];
    private LynxModule[] m_hubs = new LynxModule[0];
    private Gamepad m_sdkGamepad1 = null;
    private Gamepad m_sdkGamepad2 = null;
    private final Gamepad m_mergedGamepad1 = new Gamepad();
    private final Gamepad m_mergedGamepad2 = new Gamepad();
    private long m_lastTelemetryNanos = 0L;
    private long m_lastLoopNanos = 0L;
    private double m_loopMs = 0.0;
    private double m_avgLoopMs = 0.0;
    private double m_maxLoopMs = 0.0;
    private String m_topBehaviorName = "--";
    private double m_topBehaviorMs = 0.0;

    public abstract void Init();
    public abstract void Start();
    public abstract void Loop();
    public abstract void Stop();

    private void initBulkCaching() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        m_hubs = hubs.toArray(new LynxModule[0]);
        for (int i = 0; i < m_hubs.length; i++) {
            m_hubs[i].setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            m_hubs[i].clearBulkCache();
        }
    }

    private void clearBulkCaches() {
        for (int i = 0; i < m_hubs.length; i++) {
            m_hubs[i].clearBulkCache();
        }
    }

    /**
     * 統一回報硬體缺少或停用訊息到 RobotLog、實體 DS 與 Panels Web Driver Station。
     */
    public final void reportHardwareWarning(String subsystem, String message) {
        String line = "[HW WARN] " + subsystem + ": " + message;
        RobotLog.ww(TAG, line);
        if (telemetry != null) {
            telemetry.addLine(line);
        }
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
        target.copy(combined);
    }

    /**
     * FTC SDK 的 OpModeManagerImpl 會在每個週期覆寫 activeOpMode.gamepad1 / gamepad2 回到 SDK 原始物件，
     * 因此在 init / init_loop / start / loop 開頭都必須重新同步並指派合併後的手把。
     */
    private void refreshMergedGamepads() {
        if (gamepad1 != m_mergedGamepad1) {
            m_sdkGamepad1 = gamepad1;
        }
        if (gamepad2 != m_mergedGamepad2) {
            m_sdkGamepad2 = gamepad2;
        }
        syncMergedGamepad(m_mergedGamepad1, m_sdkGamepad1, PanelsGamepad.INSTANCE.getFirstManager());
        syncMergedGamepad(m_mergedGamepad2, m_sdkGamepad2, PanelsGamepad.INSTANCE.getSecondManager());
        gamepad1 = m_mergedGamepad1;
        gamepad2 = m_mergedGamepad2;
    }

    @Override
    public final void init() {
        scanGlobalBehaviors();
        s_current = this;
        m_behaviors.clear();
        m_localArray = new OpBehavior[0];
        m_initializedBehaviors.clear();

        // 保留 SDK 原始手把參考，並以合併手把取代 gamepad1 / gamepad2（同時支援實體 DS 與網頁 DS）
        m_mergedGamepad1.resetEdgeDetection();
        m_mergedGamepad2.resetEdgeDetection();
        refreshMergedGamepads();

        // 統一啟用 MANUAL Bulk Caching，每個 loop 只讀一次 Control/Expansion Hub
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
            OpBehavior behavior = globals[i];
            telemetry.addLine("init sub-system " + behavior.getClass().getSimpleName());
            try {
                behavior.Init();
            } catch (RuntimeException e) {
                reportHardwareWarning(behavior.getClass().getSimpleName(), "Init 發生例外：" + e.getMessage());
                throw e;
            }
            m_initializedBehaviors.add(behavior);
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
            OpBehavior behavior = globals[i];
            if (!m_initializedBehaviors.contains(behavior)) {
                behavior.m_object = this;
                telemetry.addLine("init sub-system " + behavior.getClass().getSimpleName());
                try {
                    behavior.Init();
                } catch (RuntimeException e) {
                    reportHardwareWarning(behavior.getClass().getSimpleName(), "Init 發生例外：" + e.getMessage());
                    throw e;
                }
                m_initializedBehaviors.add(behavior);
            }
        }
        OpBehavior[] locals = m_localArray;
        for (int i = 0; i < locals.length; i++) {
            OpBehavior behavior = locals[i];
            if (!m_initializedBehaviors.contains(behavior)) {
                try {
                    behavior.Init();
                } catch (RuntimeException e) {
                    reportHardwareWarning(behavior.getClass().getSimpleName(), "Init 發生例外：" + e.getMessage());
                    throw e;
                }
                m_initializedBehaviors.add(behavior);
            }
        }

        // 確保子系統初始化過程中若被改回 AUTO，重新統一鎖定為 MANUAL
        for (int i = 0; i < m_hubs.length; i++) {
            m_hubs[i].setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    @Override
    public void init_loop() {
        refreshMergedGamepads();
    }

    @Override
    public final void start() {
        clearBulkCaches();
        refreshMergedGamepads();
        m_lastTelemetryNanos = 0L;
        m_lastLoopNanos = 0L;
        m_loopMs = 0.0;
        m_avgLoopMs = 0.0;
        m_maxLoopMs = 0.0;
        Debug.setLogCycle(true);

        Start();
        OpBehavior[] locals = m_localArray;
        for (int i = 0; i < locals.length; i++) {
            locals[i].Start();
        }
        OpBehavior[] globals = s_globalArray;
        for (int i = 0; i < globals.length; i++) {
            globals[i].Start();
        }
    }

    @Override
    public final void loop() {
        // 每個 loop 最前面只清一次 bulk cache，後續所有感測器讀取共用同一次通訊
        clearBulkCaches();

        // 同步實體 DS 與 Panels 網頁 Driver Station 的手把狀態，並重新指派 gamepad1 / gamepad2
        refreshMergedGamepads();

        long now = System.nanoTime();
        if (m_lastLoopNanos != 0L) {
            m_loopMs = (now - m_lastLoopNanos) * 1e-6;
            m_avgLoopMs = (m_avgLoopMs == 0.0) ? m_loopMs : (m_avgLoopMs * 0.9 + m_loopMs * 0.1);
            if (m_loopMs > m_maxLoopMs) {
                m_maxLoopMs = m_loopMs;
            }
        }
        m_lastLoopNanos = now;

        boolean logCycle = (now - m_lastTelemetryNanos >= TELEMETRY_INTERVAL_NANOS);
        if (logCycle) {
            m_lastTelemetryNanos = now;
            telemetry.clear();
        }
        Debug.setLogCycle(logCycle);

        if (logCycle && m_avgLoopMs > 0.0) {
            Debug.Log(String.format(Locale.US,
                    "Loop: %.2f ms (%.0f Hz) | avg %.2f | max %.2f | top: %s %.1fms",
                    m_loopMs, 1000.0 / m_avgLoopMs, m_avgLoopMs, m_maxLoopMs,
                    m_topBehaviorName, m_topBehaviorMs));
        }

        long t0 = System.nanoTime();
        Loop();
        long dtTop = System.nanoTime() - t0;
        String topName = "OpMode";

        OpBehavior[] locals = m_localArray;
        for (int i = 0; i < locals.length; i++) {
            long ts = System.nanoTime();
            locals[i].Loop();
            long dt = System.nanoTime() - ts;
            if (dt > dtTop) {
                dtTop = dt;
                topName = locals[i].getClass().getSimpleName();
            }
        }
        OpBehavior[] globals = s_globalArray;
        for (int i = 0; i < globals.length; i++) {
            long ts = System.nanoTime();
            globals[i].Loop();
            long dt = System.nanoTime() - ts;
            if (dt > dtTop) {
                dtTop = dt;
                topName = globals[i].getClass().getSimpleName();
            }
        }
        m_topBehaviorName = topName;
        m_topBehaviorMs = dtTop * 1e-6;
    }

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

    @Override
    public final void stop() {
        Debug.setLogCycle(true);
        Stop();
        OpBehavior[] locals = m_localArray;
        for (int i = 0; i < locals.length; i++) {
            locals[i].Stop();
            locals[i].m_object = null;
        }
        m_behaviors.clear();
        m_localArray = new OpBehavior[0];

        OpBehavior[] globals = s_globalArray;
        for (int i = 0; i < globals.length; i++) {
            globals[i].Stop();
            globals[i].m_object = null;
        }
        m_initializedBehaviors.clear();
        m_hubs = new LynxModule[0];
        if (m_sdkGamepad1 != null) {
            gamepad1 = m_sdkGamepad1;
            m_sdkGamepad1 = null;
        }
        if (m_sdkGamepad2 != null) {
            gamepad2 = m_sdkGamepad2;
            m_sdkGamepad2 = null;
        }
        s_current = null;
    }

    public final void RegisterBehavior(OpBehavior behavior) {
        if (behavior == null || s_globalBehaviors.contains(behavior)) {
            return;
        }
        behavior.m_object = this;
        if (m_behaviors.add(behavior)) {
            m_localArray = m_behaviors.toArray(new OpBehavior[0]);
        }
    }

    public final void UnregisterBehavior(OpBehavior behavior) {
        if (behavior != null && behavior.m_object == this) {
            if (m_behaviors.remove(behavior)) {
                m_localArray = m_behaviors.toArray(new OpBehavior[0]);
            }
            behavior.m_object = null;
        }
    }
}
