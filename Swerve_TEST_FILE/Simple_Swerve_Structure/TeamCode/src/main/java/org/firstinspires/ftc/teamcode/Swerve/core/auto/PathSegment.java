package org.firstinspires.ftc.teamcode.Swerve.core.auto;

import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;

import java.util.ArrayList;
import java.util.List;

/**
 * 一次「從停到停」的行駛（PathBuilder.build() 產生）
 *
 *   - 用 passThrough() 接起來的好幾段會合成同一個 PathSegment，中間不停車
 *   - 終點動作：停車後執行；路點動作：經過那一點時執行（車子還在跑）
 *
 * 單位：m、rad
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 讀取
 *   4. 內部類別：Action（動作）、Waypoint（路點動作）
 */
public final class PathSegment {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    public final String label;            // 畫面顯示用，例如「直線到 (24, 0)」
    public final SampledPath path;        // 路徑表
    public final Pose2d targetPose;       // 終點位置與朝向，單位 m / rad
    final boolean settle;                 // true = 終點要停穩；false = 停下就接下一段（急轉彎的 passThrough）
    final Action endAction;               // 終點動作，可為 null
    final List<Waypoint> waypoints;       // 路點動作，照經過的順序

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
        final double waitSec;               // 單位 s
        final Runnable body;
        boolean onlyWhenArrived = false;    // true = 沒到點就跳過

        public Action(String name, double waitSec, Runnable body) {
            this.name = name;
            this.waitSec = Math.max(0.0, waitSec);
            this.body = body;
        }

        /** 只有真的到點才執行；被擋住沒到，或車頭還差 10° 以上，就跳過這個動作 */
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
