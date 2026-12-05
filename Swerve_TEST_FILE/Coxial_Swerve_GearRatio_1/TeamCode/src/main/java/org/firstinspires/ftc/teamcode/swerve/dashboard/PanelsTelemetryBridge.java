package org.firstinspires.ftc.teamcode.swerve.dashboard;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

public class PanelsTelemetryBridge {
    // Panels 不同版本的 package/API 名稱可能不同。
    // 這裡用 reflection 嘗試綁定可用方法，避免小版本 API 變動就讓整個 TeamCode 編譯失敗。
    private Object telemetryManager;
    private Method graphMethod;
    private Method addDataMethod;
    private Method debugMethod;
    private Method updateMethod;
    private boolean initialized;
    private boolean available;

    public void graph(String key, double value) {
        ensureInitialized();
        if (!available || (graphMethod == null && addDataMethod == null)) {
            return;
        }
        try {
            // 優先送到 Panels Graph；如果該版本沒有 graph()，退回一般 telemetry data。
            if (graphMethod != null) {
                graphMethod.invoke(telemetryManager, key, value);
            } else {
                addDataMethod.invoke(telemetryManager, key, value);
            }
        } catch (Exception ignored) {
            available = false;
        }
    }

    public void debug(String message) {
        ensureInitialized();
        if (!available || debugMethod == null) {
            return;
        }
        try {
            debugMethod.invoke(telemetryManager, message);
        } catch (Exception ignored) {
            available = false;
        }
    }

    public void update(Telemetry driverStationTelemetry) {
        ensureInitialized();
        if (!available || updateMethod == null) {
            return;
        }
        try {
            updateMethod.invoke(telemetryManager, driverStationTelemetry);
        } catch (Exception ignored) {
            available = false;
        }
    }

    public boolean isAvailable() {
        ensureInitialized();
        return available;
    }

    private void ensureInitialized() {
        if (initialized) {
            return;
        }
        initialized = true;
        // 只初始化一次。找不到 Panels 時讓 available=false，OpMode 仍可正常用 Driver Station telemetry。
        available = tryLegacyPanelsApi() || tryNewTelemetrySingleton();
    }

    private boolean tryLegacyPanelsApi() {
        try {
            // 舊版 Panels 文件常見入口。
            Class<?> panelsClass = Class.forName("com.bylazar.ftcontrol.panels.Panels");
            Method getTelemetry = panelsClass.getMethod("getTelemetry");
            telemetryManager = getTelemetry.invoke(null);
            telemetryManager = unwrapTelemetryManagerIfNeeded(telemetryManager);
            bindMethods(telemetryManager.getClass());
            return graphMethod != null || addDataMethod != null;
        } catch (Exception ignored) {
            return false;
        }
    }

    private boolean tryNewTelemetrySingleton() {
        // 新版或不同範例可能使用這些入口。成功找到任一個就使用。
        String[] candidates = {
                "com.bylazar.telemetry.PanelsTelemetry",
                "com.bylazar.telemetry.TelemetryManager",
                "com.bylazar.ftcontrol.panels.integration.TelemetryManager"
        };
        for (String candidate : candidates) {
            try {
                Class<?> clazz = Class.forName(candidate);
                telemetryManager = getSingletonOrConstruct(clazz);
                if (telemetryManager == null) {
                    continue;
                }
                telemetryManager = unwrapTelemetryManagerIfNeeded(telemetryManager);
                bindMethods(telemetryManager.getClass());
                if (graphMethod != null || addDataMethod != null) {
                    return true;
                }
            } catch (Exception ignored) {
            }
        }
        return false;
    }

    private Object unwrapTelemetryManagerIfNeeded(Object candidate) {
        try {
            // 有些 API 先回傳外層物件，需要再 getTelemetry() 才是真正可 graph 的 manager。
            Method getTelemetry = candidate.getClass().getMethod("getTelemetry");
            Object manager = getTelemetry.invoke(candidate);
            return manager == null ? candidate : manager;
        } catch (Exception ignored) {
            return candidate;
        }
    }

    private Object getSingletonOrConstruct(Class<?> clazz) throws Exception {
        try {
            // Kotlin object 或 singleton 寫法常用 INSTANCE。
            Field instance = clazz.getField("INSTANCE");
            return instance.get(null);
        } catch (Exception ignored) {
        }
        try {
            // 如果不是 singleton，就嘗試用無參數建構子。
            return clazz.getConstructor().newInstance();
        } catch (Exception ignored) {
            return null;
        }
    }

    private void bindMethods(Class<?> clazz) {
        // 依序找我們需要的功能：畫 graph、印 debug、更新到 Driver Station telemetry。
        graphMethod = findMethod(clazz, "graph", String.class, double.class);
        if (graphMethod == null) {
            graphMethod = findMethod(clazz, "graph", String.class, Double.class);
        }
        addDataMethod = findMethod(clazz, "addData", String.class, Object.class);
        if (addDataMethod == null) {
            addDataMethod = findMethod(clazz, "addData", String.class, String.class);
        }
        debugMethod = findMethod(clazz, "debug", String.class);
        if (debugMethod == null) {
            debugMethod = findMethod(clazz, "addLine", String.class);
        }
        updateMethod = findMethod(clazz, "update", Telemetry.class);
    }

    private Method findMethod(Class<?> clazz, String name, Class<?>... parameterTypes) {
        try {
            return clazz.getMethod(name, parameterTypes);
        } catch (Exception ignored) {
            return null;
        }
    }
}
