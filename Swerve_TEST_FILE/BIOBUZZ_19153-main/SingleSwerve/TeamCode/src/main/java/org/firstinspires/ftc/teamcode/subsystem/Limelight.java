package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;

public class Limelight extends OpBehavior {
    private static final long POLL_INTERVAL_NANOS = 40_000_000L; // 25 Hz，降低背景輪詢與 JSON GC 開銷

    private Limelight() {
    }

    private static Limelight m_instance;

    static {
        m_instance = new Limelight();
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    public static Limelight getInstance() {
        return m_instance;
    }

    private Limelight3A m_limelight;
    private int m_currentPipeline = -1;
    private long m_lastPollNanos = 0L;
    private static LLResult result;

    @Override
    public void Init() {
        result = null;
        m_currentPipeline = -1;
        m_lastPollNanos = 0L;
        if (!Config.isLimelightEnable) {
            m_limelight = null;
            return;
        }
        m_limelight = m_object.hardwareMap.tryGet(Limelight3A.class, Config.limelightName);
        if (m_limelight != null) {
            m_limelight.setPollRateHz(50);
            m_limelight.start();
        } else {
            m_object.reportHardwareWarning("Limelight", "找不到 \"" + Config.limelightName + "\"，已自動略過");
        }
    }

    @Override
    public void Start() {
        if (m_limelight != null) {
            m_limelight.start();
        }
    }

    @Override
    public void Loop() {
        if (m_limelight == null || !Config.isLimelightEnable) {
            return;
        }

        int targetPipeline = (OpModeStorage.team == OpModeStorage.Team.Blue) ? 0 : 1;
        if (targetPipeline != m_currentPipeline) {
            m_limelight.pipelineSwitch(targetPipeline);
            m_currentPipeline = targetPipeline;
        }

        long now = System.nanoTime();
        if (now - m_lastPollNanos >= POLL_INTERVAL_NANOS) {
            m_lastPollNanos = now;
            result = m_limelight.getLatestResult();
        }
    }

    @Override
    public void Stop() {
        if (m_limelight != null) {
            m_limelight.stop();
            m_limelight = null;
        }
        m_currentPipeline = -1;
        m_lastPollNanos = 0L;
        result = null;
    }

    public static double getTx() {
        return (result != null) ? result.getTx() : 0.0;
    }

    public static double getTy() {
        return (result != null) ? result.getTy() : 0.0;
    }

    public static boolean isValid() {
        return result != null && result.isValid();
    }
}
