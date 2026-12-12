package org.firstinspires.ftc.teamcode.Swerve;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;

/**
 * Auto → TeleOp 位置交接（計畫 1-6）
 *
 *   Auto 每圈呼叫 save() 把目前位置存起來；
 *   TeleOp 建立 SwerveSubsystem 時呼叫 consume()，存值沒過期就從那個位置開始。
 *
 * * static 欄位在 Robot Controller App 沒重開前都會保留，換 OpMode 也不會清掉
 * ! 重開 App / Control Hub 斷電後就沒有存值，TeleOp 會退回 TeleOpStartConstants
 * ! 存的是 SwerveSubsystem.getPose() 那一套：方向跟 Pedro 場地座標相同，但單位是 m / rad
 * ! Pedro 本身用 in / rad，從 Pedro Follower 存值時 x、y 要先換成公尺
 *
 * 檔案分區：
 *   1. 欄位：存值
 *   2. 建構子（不允許建立）
 *   3. 存取方法（save / consume / clear）
 */
public final class PoseStorage {

    // =====================================================================
    // 1. 欄位：存值（Auto 與 TeleOp 可能在不同執行緒，存取一律經過 synchronized 方法）
    // =====================================================================

    private static Pose2d lastPose = null;      // 單位 m / rad：最後一次存的位置，null = 沒有存值
    private static long savedAtMillis = 0L;     // 單位 ms：存值的時間（System.currentTimeMillis()）

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    private PoseStorage() {
        // 只有 static 方法，不需要建立物件
    }

    // =====================================================================
    // 3. 存取方法
    // =====================================================================

    /** 存目前位置（Auto 每圈呼叫）；pose = null 時等同 clear() */
    public static synchronized void save(Pose2d pose) {
        lastPose = pose;
        savedAtMillis = System.currentTimeMillis();
    }

    /**
     * 取出存值並清掉（只能用一次）
     *
     * @param maxAgeSec 單位 s：存值超過這個時間就當作過期
     * @return 存的位置；沒有存值或已過期時回傳 null
     */
    public static synchronized Pose2d consume(double maxAgeSec) {
        // 3-1 取出後立刻清掉，避免下一次 TeleOp 又用到同一筆舊值
        Pose2d pose = lastPose;
        long ageMillis = System.currentTimeMillis() - savedAtMillis;
        clear();

        // 3-2 沒有存值、時間異常（負的）或過期 → 不用
        if (pose == null) return null;
        if (ageMillis < 0L || ageMillis > maxAgeSec * 1000.0) return null;
        return pose;
    }

    /** 清掉存值 */
    public static synchronized void clear() {
        lastPose = null;
        savedAtMillis = 0L;
    }
}
