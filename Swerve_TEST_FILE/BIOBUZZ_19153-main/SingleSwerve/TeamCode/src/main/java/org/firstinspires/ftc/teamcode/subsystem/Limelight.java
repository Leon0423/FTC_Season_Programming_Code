package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;

/**
 * Limelight 3A：依聯盟切換 pipeline，提供最新的 tx / ty
 *
 *   影像由 SDK 的背景執行緒抓取，這裡只在有人要用時取最新一筆，不佔主迴圈時間。
 *
 * 檔案分區：
 *   1. 單例
 *   2. 感測器讀取
 *   3. 生命週期
 */
public class Limelight extends OpBehavior {
    private static final int POLL_RATE_HZ = 50;
    private static final long MAX_STALENESS_MS = 200; // 影像比這個舊就不採用

    // =====================================================================
    // 1. 單例
    // =====================================================================

    private static final Limelight m_instance = new Limelight();

    static {
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    private Limelight() {
    }

    public static Limelight getInstance() {
        return m_instance;
    }

    private Limelight3A m_limelight;

    // =====================================================================
    // 2. 感測器讀取（單位 deg；沒有目標時 tx / ty 為 0，先用 isValid() 判斷）
    // =====================================================================

    private static LLResult latest() {
        return (m_instance.m_limelight != null) ? m_instance.m_limelight.getLatestResult() : null;
    }

    public static double getTx() {
        LLResult result = latest();
        return (result != null) ? result.getTx() : 0.0;
    }

    public static double getTy() {
        LLResult result = latest();
        return (result != null) ? result.getTy() : 0.0;
    }

    public static boolean isValid() {
        LLResult result = latest();
        // ! 相機斷線時 SDK 會一直回傳最後一筆，不看時間的話會以為目標還在
        return result != null && result.isValid() && result.getStaleness() <= MAX_STALENESS_MS;
    }

    // =====================================================================
    // 3. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        m_limelight = null;
        if (!Config.isLimelightEnable) {
            return;
        }
        m_limelight = m_object.hardwareMap.tryGet(Limelight3A.class, Config.limelightName);
        if (m_limelight != null) {
            m_limelight.setPollRateHz(POLL_RATE_HZ);
            m_limelight.start();
        } else {
            m_object.reportHardwareWarning("Limelight", "找不到 \"" + Config.limelightName + "\"，已自動略過");
        }
    }

    @Override
    public void Start() {
        if (m_limelight == null) {
            return;
        }
        // ! pipelineSwitch 是同步的網路請求（相機沒回應時最久卡 15 秒），不可在主迴圈執行，
        // ! 所以丟到背景執行緒切一次就結束
        Limelight3A limelight = m_limelight;
        int pipeline = (OpModeStorage.team == OpModeStorage.Team.Blue) ? 0 : 1;
        new Thread(() -> {
            if (!limelight.pipelineSwitch(pipeline)) {
                RobotLog.ww("Limelight", "切換 pipeline " + pipeline + " 失敗");
            }
        }, "LimelightPipeline").start();
    }

    @Override
    public void Loop() {
    }

    @Override
    public void Stop() {
        if (m_limelight != null) {
            m_limelight.stop();
            m_limelight = null;
        }
    }
}
