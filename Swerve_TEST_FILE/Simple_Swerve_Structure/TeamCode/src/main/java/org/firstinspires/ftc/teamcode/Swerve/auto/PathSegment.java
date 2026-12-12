package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;

/**
 * 一段路徑（PathBuilder 產生）：直線 = DriveToPose；曲線 = CurveFollower
 *
 *   每段終點都會停下來，到點（atTarget）後執行 action（可為 null），再換下一段。
 *   單位：位置 m、角度 rad、速度 m/s（英寸 / deg 已在 PathBuilder 換算過）。
 *
 * 檔案分區：
 *   1. 段的種類
 *   2. 欄位
 *   3. 建構子
 *   4. 工具方法
 */
public final class PathSegment {

    // =====================================================================
    // 1. 段的種類
    // =====================================================================

    public enum Type {
        LINE,   // 直線：DriveToPoseController
        CURVE   // 曲線：CurveFollower（最後交給 DriveToPose 停穩）
    }

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    public final Type type;
    public final Pose2d targetPose;     // 終點（m, rad）
    public final double maxSpeedMps;    // 這段的速度上限，單位 m/s
    public final BezierCurve curve;     // 直線段為 null
    public Runnable action;             // 到點後執行的動作（可為 null）
    public final String label;          // telemetry 顯示用

    // =====================================================================
    // 3. 建構子
    // =====================================================================

    public PathSegment(Type type, Pose2d targetPose, double maxSpeedMps, BezierCurve curve, String label) {
        if (type == null || targetPose == null) {
            throw new IllegalArgumentException("type / targetPose 不可為 null");
        }
        if (type == Type.CURVE && curve == null) {
            throw new IllegalArgumentException("曲線段的 curve 不可為 null");
        }
        this.type = type;
        this.targetPose = targetPose;
        this.maxSpeedMps = maxSpeedMps;
        this.curve = (type == Type.CURVE) ? curve : null;
        this.action = null;
        this.label = label != null ? label : type.name();
    }

    // =====================================================================
    // 4. 工具方法
    // =====================================================================

    public boolean isCurve() {
        return type == Type.CURVE;
    }

    @Override
    public String toString() {
        return label;
    }
}
