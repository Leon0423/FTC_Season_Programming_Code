package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;

/**
 * 一段路徑（PathBuilder 產生）
 *
 *   - curve == null：直線（DriveToPoseController）
 *   - curve != null：曲線（CurveFollower）
 *   - 每段終點都會停下來，到點（atTarget）後執行 action（可為 null），再換下一段
 *
 * 單位：位置 m、角度 rad、速度 m/s（in / deg 已在 PathBuilder 換算過）
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 工具方法
 */
public final class PathSegment {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    public final Pose2d targetPose;     // 終點，單位 m / rad
    public final double maxSpeedMps;    // 單位 m/s，這段的速度上限
    public final BezierCurve curve;     // 直線段為 null
    public Runnable action;             // 到點後執行的動作（可為 null）
    public final String label;          // telemetry 顯示用

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public PathSegment(Pose2d targetPose, double maxSpeedMps, BezierCurve curve, String label) {
        this.targetPose = targetPose;
        this.maxSpeedMps = maxSpeedMps;
        this.curve = curve;
        this.label = label;
    }

    // =====================================================================
    // 3. 工具方法
    // =====================================================================

    /** true = 曲線段 */
    public boolean isCurve() {
        return curve != null;
    }
}
