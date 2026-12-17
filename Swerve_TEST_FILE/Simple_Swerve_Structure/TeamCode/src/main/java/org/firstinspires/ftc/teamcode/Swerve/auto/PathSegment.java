package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;

/**
 * 一段路徑（PathBuilder 產生）：curve == null 是直線（DriveToPose），否則是曲線（CurveFollower）
 *
 *   每段終點都會停下來，到點（atTarget）後執行 action（可為 null），再換下一段。
 *   單位：位置 m、角度 rad、速度 m/s（英寸 / deg 已在 PathBuilder 換算過）。
 */
public final class PathSegment {

    public final Pose2d targetPose;     // 終點（m, rad）
    public final double maxSpeedMps;    // 這段的速度上限，單位 m/s
    public final BezierCurve curve;     // 直線段為 null
    public Runnable action;             // 到點後執行的動作（可為 null）
    public final String label;          // telemetry 顯示用

    public PathSegment(Pose2d targetPose, double maxSpeedMps, BezierCurve curve, String label) {
        this.targetPose = targetPose;
        this.maxSpeedMps = maxSpeedMps;
        this.curve = curve;
        this.label = label;
    }

    public boolean isCurve() {
        return curve != null;
    }
}
