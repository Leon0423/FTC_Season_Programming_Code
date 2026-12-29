package org.firstinspires.ftc.teamcode.Swerve.core.auto;

import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;

import java.util.ArrayList;
import java.util.List;

/** 一次「從停到停」的行駛 */
public final class PathSegment {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    public final String label;
    public final SampledPath path;        // 路徑表
    public final Pose2d targetPose;
    final boolean settle;                 // true = 終點要停穩
    final Action endAction;               // 終點動作，可為 null
    final List<Waypoint> waypoints;       // 路點動作

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    PathSegment(String label, SampledPath path, Pose2d targetPose, boolean settle,
                Action endAction, List<Waypoint> waypoints) {
        this.label = label;
        this.path = path;
        this.targetPose = targetPose;
        this.settle = settle;
        this.endAction = endAction;
        this.waypoints = waypoints;
    }

    // =====================================================================
    // 3. 讀取
    // =====================================================================

    /** true = 原地轉（沒有行進方向） */
    public boolean isTurn() {
        return path.lengthMeters <= 0.0;
    }

    /** 整條路徑的點 {x0, y0, x1, y1, ...} (m)，每 5 cm 一點，給 PanelsView 畫在場地上 */
    public static double[] outline(List<PathSegment> segments) {
        List<Double> points = new ArrayList<>();
        for (PathSegment segment : segments) {
            for (int i = 0; i < segment.path.count; i += 5) {
                points.add(segment.path.xMeters[i]);
                points.add(segment.path.yMeters[i]);
            }
            points.add(segment.targetPose.getX());
            points.add(segment.targetPose.getY());
        }
        double[] xy = new double[points.size()];
        for (int i = 0; i < xy.length; i++) xy[i] = points.get(i);
        return xy;
    }

    // =====================================================================
    // 4. 內部類別
    // =====================================================================

    /** 動作：要做的事 + 做完後等幾秒 */
    public static final class Action {
        final String name;
        final double waitSec;
        final Runnable body;
        boolean onlyWhenArrived = false;    // true = 沒到點就跳過

        public Action(String name, double waitSec, Runnable body) {
            this.name = name;
            this.waitSec = Math.max(0.0, waitSec);
            this.body = body;
        }

        /** 只有真的到點才執行 */
        public Action onlyWhenArrived() {
            onlyWhenArrived = true;
            return this;
        }
    }

    /** 路點動作：走到 progressMeters 時執行 */
    static final class Waypoint {
        final double progressMeters;
        final Action action;

        Waypoint(double progressMeters, Action action) {
            this.progressMeters = progressMeters;
            this.action = action;
        }
    }
}
