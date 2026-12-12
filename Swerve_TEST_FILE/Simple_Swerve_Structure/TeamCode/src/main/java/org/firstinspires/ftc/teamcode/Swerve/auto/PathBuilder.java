package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * 路徑段建立工具（計畫 1-4、2-4）
 *
 *   場地座標 = Pedro 場地座標（英寸、逆時針為正、heading 0 = 朝 +x），可直接從 Pedro Visualizer 抄點。
 *   - 英寸 / deg → m / rad 只在這個類別換算一次（DistanceUnit.INCH.toMeters()、Math.toRadians()），
 *   - 之後所有控制器都用 m / rad。
 *   注意：「+x 往前、+y 往左」是車子座標，只有 heading = 0 時跟場地軸重合，不要拿來換算 Visualizer 的點
 *
 *   用法：
 *     List<PathSegment> path = new PathBuilder(8.0, 64.0, 0.0, gains)
 *         .line(24.0, 0.0, 90.0, 0.8).then(() -> claw.open())
 *         .curve(new double[][]{{36.0, 24.0}}, 24.0, 48.0, 180.0, 0.6)
 *         .line(48.0, 48.0, 180.0)   // 不帶速度 → 用 AutoConstants.kDefaultSegmentSpeedMps
 *         .build();
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 加入路徑段
 *   4. 輸出
 *   5. 工具方法
 */
public final class PathBuilder {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private final AutoGains gains;
    private final Pose2d startPose;                 // 起點（m, rad）
    private final List<PathSegment> segments = new ArrayList<>();

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /**
     * @param startXInches     起點 x，單位 in（Pedro 場地座標）
     * @param startYInches     起點 y，單位 in
     * @param startHeadingDeg  起點車頭角度，單位 deg（逆時針為正，0 = 朝 +x）
     * @param gains            建曲線用（取樣點數、速度表）
     */
    public PathBuilder(double startXInches, double startYInches, double startHeadingDeg, AutoGains gains) {
        if (gains == null) {
            throw new IllegalArgumentException("gains 不可為 null");
        }
        requireFinite(startXInches, "startXInches");
        requireFinite(startYInches, "startYInches");
        requireFinite(startHeadingDeg, "startHeadingDeg");
        this.gains = gains;
        this.startPose = toPose(startXInches, startYInches, startHeadingDeg);
    }

    // =====================================================================
    // 3. 加入路徑段
    // =====================================================================

    /**
     * 直線段：從上一段終點直線走到 (x, y)，終點車頭角度 headingDeg
     *
     * @param xInches     終點 x，單位 in
     * @param yInches     終點 y，單位 in
     * @param headingDeg  終點車頭角度，單位 deg
     * @param maxSpeedMps 這段的速度上限，單位 m/s
     */
    public PathBuilder line(double xInches, double yInches, double headingDeg, double maxSpeedMps) {
        requireFinite(xInches, "xInches");
        requireFinite(yInches, "yInches");
        requireFinite(headingDeg, "headingDeg");
        requireSpeed(maxSpeedMps);
        Pose2d target = toPose(xInches, yInches, headingDeg);
        String label = String.format("#%d line → (%.1f, %.1f in, %.1f°) ≤ %.2f m/s",
                segments.size() + 1, xInches, yInches, headingDeg, maxSpeedMps);
        segments.add(new PathSegment(PathSegment.Type.LINE, target, maxSpeedMps, null, label));
        return this;
    }

    /** 直線段，速度上限用 AutoConstants.kDefaultSegmentSpeedMps（其餘參數同上） */
    public PathBuilder line(double xInches, double yInches, double headingDeg) {
        return line(xInches, yInches, headingDeg, AutoConstants.kDefaultSegmentSpeedMps);
    }

    /**
     * 曲線段：起點 = 上一段終點，中間控制點照 Pedro Visualizer 順序抄
     *
     * @param controlPointsInches 控制點 {{x, y}, ...}，單位 in；可以有任意多個（null / 空 = 直線）
     * @param xInches             終點 x，單位 in
     * @param yInches             終點 y，單位 in
     * @param headingDeg          終點車頭角度，單位 deg（整段慢慢轉過去）
     * @param maxSpeedMps         這段的速度上限，單位 m/s
     */
    public PathBuilder curve(double[][] controlPointsInches, double xInches, double yInches,
                             double headingDeg, double maxSpeedMps) {
        requireFinite(xInches, "xInches");
        requireFinite(yInches, "yInches");
        requireFinite(headingDeg, "headingDeg");
        requireSpeed(maxSpeedMps);
        int controlCount = controlPointsInches == null ? 0 : controlPointsInches.length;

        // 3-1 起點 = 上一段終點（m）
        Pose2d previousEnd = getLastEndPose();
        double[][] pointsMeters = new double[controlCount + 2][];
        pointsMeters[0] = new double[]{previousEnd.getX(), previousEnd.getY()};

        // 3-2 控制點：英寸 → m（只在這裡換算）
        for (int i = 0; i < controlCount; i++) {
            double[] p = controlPointsInches[i];
            if (p == null || p.length < 2) {
                throw new IllegalArgumentException("第 " + i + " 個控制點必須是 {x, y}");
            }
            requireFinite(p[0], "controlPoint x");
            requireFinite(p[1], "controlPoint y");
            pointsMeters[i + 1] = new double[]{
                    DistanceUnit.INCH.toMeters(p[0]),
                    DistanceUnit.INCH.toMeters(p[1])};
        }

        // 3-3 終點
        Pose2d target = toPose(xInches, yInches, headingDeg);
        pointsMeters[controlCount + 1] = new double[]{target.getX(), target.getY()};

        // 3-4 建曲線（取樣表與速度表在這裡算好，init 時完成）
        BezierCurve bezier = new BezierCurve(pointsMeters, gains);
        String label = String.format("#%d curve(%d cp) → (%.1f, %.1f in, %.1f°) ≤ %.2f m/s",
                segments.size() + 1, controlCount, xInches, yInches, headingDeg, maxSpeedMps);
        segments.add(new PathSegment(PathSegment.Type.CURVE, target, maxSpeedMps, bezier, label));
        return this;
    }

    /** 曲線段，速度上限用 AutoConstants.kDefaultSegmentSpeedMps（其餘參數同上） */
    public PathBuilder curve(double[][] controlPointsInches, double xInches, double yInches, double headingDeg) {
        return curve(controlPointsInches, xInches, yInches, headingDeg, AutoConstants.kDefaultSegmentSpeedMps);
    }

    /** 最後一段到點後要執行的動作 */
    public PathBuilder then(Runnable action) {
        if (segments.isEmpty()) {
            throw new IllegalStateException("then() 必須接在 line() 或 curve() 後面");
        }
        segments.get(segments.size() - 1).action = action;
        return this;
    }

    // =====================================================================
    // 4. 輸出
    // =====================================================================

    /** 起點（m, rad），給 resetOdometry 用 */
    public Pose2d getStartPose() {
        return startPose;
    }

    /** 所有路徑段（唯讀清單） */
    public List<PathSegment> build() {
        return Collections.unmodifiableList(new ArrayList<>(segments));
    }

    // =====================================================================
    // 5. 工具方法
    // =====================================================================

    /** 上一段終點；還沒有路徑段時 = 起點 */
    private Pose2d getLastEndPose() {
        return segments.isEmpty() ? startPose : segments.get(segments.size() - 1).targetPose;
    }

    /** 英寸 / deg → m / rad（唯一換算處） */
    private static Pose2d toPose(double xInches, double yInches, double headingDeg) {
        return new Pose2d(
                DistanceUnit.INCH.toMeters(xInches),
                DistanceUnit.INCH.toMeters(yInches),
                Math.toRadians(headingDeg));
    }

    private static void requireFinite(double v, String name) {
        if (Double.isNaN(v) || Double.isInfinite(v)) {
            throw new IllegalArgumentException(name + " 必須是有限數字：" + v);
        }
    }

    private static void requireSpeed(double maxSpeedMps) {
        if (!(maxSpeedMps > 0.0) || Double.isInfinite(maxSpeedMps)) {
            throw new IllegalArgumentException("maxSpeedMps 必須 > 0：" + maxSpeedMps);
        }
    }
}
