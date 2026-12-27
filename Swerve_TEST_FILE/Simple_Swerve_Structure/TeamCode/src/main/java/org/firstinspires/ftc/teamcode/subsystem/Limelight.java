package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.LimelightConstants;

/**
 * Limelight 3A：依聯盟切換 pipeline，提供最新的目標角度
 *
 * * 影像由 SDK 的背景執行緒抓取，這裡只在有人要用時拿最新一筆，不佔主迴圈時間
 *
 * 檔案分區：
 *   1. 欄位與建構子
 *   2. 感測器讀取
 *   3. 生命週期
 */
public class Limelight extends OpBehavior {

    // =====================================================================
    // 1. 欄位與建構子
    // =====================================================================

    private final int pipeline;      // 這個聯盟要用的 pipeline
    private volatile Limelight3A camera;      // 找不到時是 null；背景執行緒也會看

    public Limelight(Alliance alliance) {
        pipeline = alliance == Alliance.RED ? LimelightConstants.kRedPipeline : LimelightConstants.kBluePipeline;
    }

    // =====================================================================
    // 2. 感測器讀取
    // =====================================================================

    /** true = 現在看得到目標（影像太舊也算看不到，例如相機斷線） */
    public boolean hasTarget() {
        return latest() != null;
    }

    /** 目標在畫面中偏左右多少 (deg，右為正)；看不到時是 0，先用 hasTarget() 判斷 */
    public double getTxDeg() {
        LLResult result = latest();
        return result != null ? result.getTx() : 0.0;
    }

    /** 目標在畫面中偏上下多少 (deg，上為正)；看不到時是 0 */
    public double getTyDeg() {
        LLResult result = latest();
        return result != null ? result.getTy() : 0.0;
    }

    /** 最新一筆可用的結果；沒有目標或太舊就是 null */
    private LLResult latest() {
        LLResult result = camera != null ? camera.getLatestResult() : null;
        // ! 相機斷線時 SDK 會一直回傳最後一筆，不看時間的話會以為目標還在
        // ! 還沒切好 pipeline 時，看到的可能是對方聯盟的目標
        boolean usable = result != null && result.isValid() && result.getPipelineIndex() == pipeline
                && result.getStaleness() <= LimelightConstants.kMaxStalenessMs;
        return usable ? result : null;
    }

    // =====================================================================
    // 3. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        camera = m_object.hardwareMap.tryGet(Limelight3A.class, LimelightConstants.kName);
        if (camera == null) {
            m_object.reportHardwareWarning("Limelight", "找不到 \"" + LimelightConstants.kName + "\"，已略過");
            return;
        }
        camera.setPollRateHz(LimelightConstants.kPollRateHz);
        camera.start();

        // ! pipelineSwitch 會等相機回應（最久 15 秒），不能在主迴圈做，所以丟到背景執行緒，切好就結束
        Limelight3A target = camera;
        new Thread(() -> {
            // * 相機還在開機時會馬上失敗，所以每秒再試，直到成功或 OpMode 結束
            while (camera == target && !target.pipelineSwitch(pipeline)) {
                RobotLog.ww("Limelight", "切換 pipeline " + pipeline + " 失敗，1 秒後再試");
                try {
                    Thread.sleep(1000);
                } catch (InterruptedException e) {
                    return;
                }
            }
        }, "LimelightPipeline").start();
    }

    @Override
    public void Start() {
    }

    @Override
    public void Loop() {
    }

    @Override
    public void Stop() {
        if (camera != null) camera.stop();
        camera = null;
    }
}
