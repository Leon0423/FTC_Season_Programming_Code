package org.firstinspires.ftc.teamcode.arch.utils;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;

// wrapper for ftc telemetry
public class Debug extends OpBehavior {
    private static final Debug m_instance;
    private static Telemetry m_telemetry;
    private static boolean s_logCycle = true;
    private static final StringBuilder s_sb = new StringBuilder(128);
    public static String separator = " ";

    static {
        m_instance = new Debug();
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    public static void setLogCycle(boolean logCycle) {
        s_logCycle = logCycle;
    }

    public static boolean isLogCycle() {
        return s_logCycle && m_telemetry != null;
    }

    public static void Log(Object... messages) {
        if (m_telemetry == null || !s_logCycle) {
            return;
        }

        s_sb.setLength(0);
        for (int i = 0; i < messages.length; i++) {
            s_sb.append(messages[i]).append(separator);
        }
        m_telemetry.addLine(s_sb.toString());
    }

    public static void LogIf(boolean isAllow, Object... messages) {
        if (isAllow && s_logCycle && m_telemetry != null) {
            Log(messages);
        }
    }

    @Override
    public void Init() {
        m_telemetry = m_object.telemetry;
    }

    @Override
    public void Start() {
    }

    @Override
    public void Loop() {
        // OpMode 會在每次 loop() 結束後自動呼叫 telemetry.update()，
        // 實際內容僅在 OpObject 排定的降頻週期（10 Hz）才刷新，避免拖慢控制迴圈。
    }

    @Override
    public void Stop() {
        m_telemetry = null;
        s_logCycle = true;
    }
}
