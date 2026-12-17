package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import java.util.Arrays;

/**
 * 距離參數化的 Bézier 曲線（計畫 2-1），init 時建好，之後只查表
 *
 *   輸入：pointsMeters[0] = 起點（上一段終點）、中間任意數量控制點、最後一個 = 終點（單位 m）
 *   建立時算一次取樣表（N = AutoConstants.kCurveSampleCount 點）：
 *     位置、切線單位向量、曲率、累積弧長 s、速度上限 vMax
 *   之後所有查詢都用 sMeters（沿曲線走了多遠的弧長，單位 m）在取樣表裡內插，不用時間。
 *   注意：查詢參數是弧長（m），不是 Bézier 的 t 參數（0 ~ 1），也不是 in
 *
 *   算點：de Casteljau（任意階數）
 *   切線：de Casteljau 最後一層兩點相減（= B'(t) / n）
 *   曲率：κ = (x'·y'' − y'·x'') / |B'|³，B' 與 B'' 都用「導數控制多邊形」再跑一次 de Casteljau 算
 *     - 選解析解而不是有限差分：不受取樣點數影響，也不會在取樣點附近放大雜訊
 *     注意：|B'| 接近 0（控制點跟端點重合）時解析曲率不可靠 → 改抄最近一個可靠取樣點的曲率
 *   速度表（L8）：
 *     1. 彎道上限 vMax[i] = √(maxLateralAccel / |κ|)；|κ| < 1e-3 時不限制
 *     2. 終點 vMax[N−1] = 0
 *     3. 反向掃描 vMax[i] = min(vMax[i], √(vMax[i+1]² + 2 × maxDecel × Δs))
 *     - 反向掃描讓車子在進急彎「之前」就開始減速，不會衝進彎道才煞車
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 查詢：長度 / 最近點
 *   4. 查詢：用 s 內插
 *   5. 取樣表（給 DesktopSim / telemetry 畫圖）
 *   6. 內部計算：de Casteljau / 曲率
 *   7. 內部計算：取樣表 / 速度表
 *   8. 工具方法
 */
public final class BezierCurve {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 常數
    private static final double kStraightCurvatureRadPerMeter = 1e-3;  // 單位 1/m：小於此值當直線，不限速
    private static final double kDegenerateDerivMeters = 1e-9;         // 單位 m：|B'| 小於此值視為退化

    // 1-2 控制點（單位 m）
    private final double[][] controlPointsMeters;

    // 1-3 取樣表
    private final int sampleCount;
    private final double[] sampleXMeters;
    private final double[] sampleYMeters;
    private final double[] sampleTangentX;      // 切線單位向量 x
    private final double[] sampleTangentY;      // 切線單位向量 y
    private final double[] sampleCurvaturePerMeter; // 有號曲率，單位 1/m（逆時針轉彎為正）
    private final double[] sampleSMeters;       // 累積弧長，單位 m
    private final double[] sampleMaxSpeedMps;   // 速度表，單位 m/s
    private final double lengthMeters;

    // 1-4 建立時用的調參值（只在建立時讀一次）
    private final double maxLateralAccelMps2;
    private final double maxDecelMps2;
    private final double closestSearchWindowMeters;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /**
     * @param pointsMeters pointsMeters[i] = {x, y}（單位 m）；[0] = 起點、最後 = 終點、中間 = 控制點
     * @param gains        讀 maxLateralAccelMps2、maxDecelMps2（取樣點數、搜尋範圍讀 AutoConstants）
     */
    public BezierCurve(double[][] pointsMeters, AutoGains gains) {
        // 2-1 檢查輸入
        if (gains == null) {
            throw new IllegalArgumentException("gains 不可為 null");
        }
        if (pointsMeters == null || pointsMeters.length < 2) {
            throw new IllegalArgumentException("Bézier 曲線至少要 2 個點（起點 + 終點）");
        }
        controlPointsMeters = new double[pointsMeters.length][];
        for (int i = 0; i < pointsMeters.length; i++) {
            double[] p = pointsMeters[i];
            if (p == null || p.length < 2 || !isFinite(p[0]) || !isFinite(p[1])) {
                throw new IllegalArgumentException("第 " + i + " 個點不是有限的 {x, y}：" + Arrays.toString(p));
            }
            controlPointsMeters[i] = new double[]{p[0], p[1]};
        }

        // 2-2 讀調參值
        sampleCount = Math.max(2, AutoConstants.kCurveSampleCount);
        maxLateralAccelMps2 = gains.maxLateralAccelMps2;
        maxDecelMps2 = gains.maxDecelMps2;
        closestSearchWindowMeters = Math.max(0.0, AutoConstants.kClosestSearchWindowMeters);

        // 2-3 建取樣表
        sampleXMeters = new double[sampleCount];
        sampleYMeters = new double[sampleCount];
        sampleTangentX = new double[sampleCount];
        sampleTangentY = new double[sampleCount];
        sampleCurvaturePerMeter = new double[sampleCount];
        sampleSMeters = new double[sampleCount];
        sampleMaxSpeedMps = new double[sampleCount];
        buildSampleTable();
        lengthMeters = sampleSMeters[sampleCount - 1];

        // 2-4 建速度表
        buildSpeedTable();
    }

    // =====================================================================
    // 3. 查詢：長度 / 最近點
    // =====================================================================

    /** 曲線總長（取樣點弦長累加），單位 m */
    public double getLengthMeters() {
        return lengthMeters;
    }

    public int getSampleCount() {
        return sampleCount;
    }

    /**
     * 曲線上離 (x, y) 最近的點的弧長 s
     *
     *   只在 [lastSMeters, lastSMeters + closestSearchWindowMeters] 範圍找，
     *   對範圍內每一段「相鄰兩取樣點之間的線段」做投影，進度才平滑。
     *   注意：只往前找：避免 S / U 形曲線上跳到另一段彎，或往回跳
     *
     * @param xMeters     目前位置 x，單位 m
     * @param yMeters     目前位置 y，單位 m
     * @param lastSMeters 上一圈的弧長 s，單位 m（不是 Bézier 的 t 參數 0 ~ 1）
     * @return 最近點的 s，單位 m（≥ lastSMeters）
     */
    public double findClosestSMeters(double xMeters, double yMeters, double lastSMeters) {
        // 3-1 搜尋範圍
        double startSMeters = clamp(isFinite(lastSMeters) ? lastSMeters : 0.0, 0.0, lengthMeters);
        double endSMeters = Math.min(lengthMeters, startSMeters + closestSearchWindowMeters);
        int firstSeg = segmentIndex(startSMeters);
        int lastSeg = segmentIndex(endSMeters);

        // 3-2 每一段做投影，取距離最小的
        double bestSMeters = startSMeters;
        double bestDistSq = Double.POSITIVE_INFINITY;
        for (int j = firstSeg; j <= lastSeg; j++) {
            double ax = sampleXMeters[j];
            double ay = sampleYMeters[j];
            double segX = sampleXMeters[j + 1] - ax;
            double segY = sampleYMeters[j + 1] - ay;
            double segLenSq = segX * segX + segY * segY;
            double u = segLenSq > 0.0
                    ? ((xMeters - ax) * segX + (yMeters - ay) * segY) / segLenSq
                    : 0.0;
            u = clamp(u, 0.0, 1.0);
            // 3-3 換成 s 並限制在搜尋範圍內，再用限制後的 s 算點
            double candSMeters = clamp(sampleSMeters[j] + u * (sampleSMeters[j + 1] - sampleSMeters[j]),
                    startSMeters, endSMeters);
            double segLengthMeters = sampleSMeters[j + 1] - sampleSMeters[j];
            double uClamped = segLengthMeters > 0.0 ? (candSMeters - sampleSMeters[j]) / segLengthMeters : 0.0;
            double px = ax + uClamped * segX;
            double py = ay + uClamped * segY;
            double distSq = (xMeters - px) * (xMeters - px) + (yMeters - py) * (yMeters - py);
            if (distSq < bestDistSq) {
                bestDistSq = distSq;
                bestSMeters = candSMeters;
            }
        }
        return Math.max(startSMeters, bestSMeters);
    }

    // =====================================================================
    // 4. 查詢：用 s 內插
    // =====================================================================

    /** 弧長 sMeters 處的點 {x, y}，單位 m（sMeters 是弧長，不是 Bézier 的 t 參數 0 ~ 1） */
    public double[] getPointMeters(double sMeters) {
        int j = segmentIndex(sMeters);
        double f = segmentFraction(j, sMeters);
        return new double[]{
                lerp(sampleXMeters[j], sampleXMeters[j + 1], f),
                lerp(sampleYMeters[j], sampleYMeters[j + 1], f)};
    }

    /** 弧長 sMeters（單位 m）處的切線單位向量 {tx, ty}（無單位） */
    public double[] getTangent(double sMeters) {
        int j = segmentIndex(sMeters);
        double f = segmentFraction(j, sMeters);
        double tx = lerp(sampleTangentX[j], sampleTangentX[j + 1], f);
        double ty = lerp(sampleTangentY[j], sampleTangentY[j + 1], f);
        double norm = Math.hypot(tx, ty);
        if (norm < 1e-9) {
            // ! 兩端切線剛好相反（尖點）時內插會抵消，改用這段弦的方向
            tx = sampleXMeters[j + 1] - sampleXMeters[j];
            ty = sampleYMeters[j + 1] - sampleYMeters[j];
            norm = Math.hypot(tx, ty);
            if (norm < 1e-12) {
                return new double[]{sampleTangentX[j], sampleTangentY[j]};
            }
        }
        return new double[]{tx / norm, ty / norm};
    }

    /** 弧長 sMeters（單位 m）處的速度上限（彎道 + 終點減速），單位 m/s */
    public double getMaxSpeedMps(double sMeters) {
        int j = segmentIndex(sMeters);
        double f = segmentFraction(j, sMeters);
        return lerp(sampleMaxSpeedMps[j], sampleMaxSpeedMps[j + 1], f);
    }

    /** 弧長 sMeters（單位 m）處的有號曲率，單位 1/m（逆時針轉彎為正） */
    public double getCurvaturePerMeter(double sMeters) {
        int j = segmentIndex(sMeters);
        double f = segmentFraction(j, sMeters);
        return lerp(sampleCurvaturePerMeter[j], sampleCurvaturePerMeter[j + 1], f);
    }

    // =====================================================================
    // 5. 取樣表（給 DesktopSim / telemetry 畫圖；回傳複本）
    // =====================================================================

    /** 取樣點 x，單位 m */
    public double[] getSampleXMeters() {
        return sampleXMeters.clone();
    }

    /** 取樣點 y，單位 m */
    public double[] getSampleYMeters() {
        return sampleYMeters.clone();
    }

    /** 取樣點累積弧長，單位 m */
    public double[] getSampleSMeters() {
        return sampleSMeters.clone();
    }

    /** 取樣點速度表，單位 m/s */
    public double[] getSampleMaxSpeedMps() {
        return sampleMaxSpeedMps.clone();
    }

    /** 控制點 {x, y}，單位 m（[0] = 起點、最後 = 終點） */
    public double[][] getControlPointsMeters() {
        double[][] copy = new double[controlPointsMeters.length][];
        for (int i = 0; i < controlPointsMeters.length; i++) {
            copy[i] = controlPointsMeters[i].clone();
        }
        return copy;
    }

    // =====================================================================
    // 6. 內部計算：de Casteljau / 曲率
    // =====================================================================

    /**
     * de Casteljau：回傳 {x, y, dx, dy}
     *   (x, y) = B(t)；(dx, dy) = 最後一層兩點相減 × 階數 = B'(t)
     */
    private static double[] deCasteljau(double[][] points, double t) {
        int n = points.length;
        double[] xs = new double[n];
        double[] ys = new double[n];
        for (int i = 0; i < n; i++) {
            xs[i] = points[i][0];
            ys[i] = points[i][1];
        }
        if (n == 1) {
            return new double[]{xs[0], ys[0], 0.0, 0.0};
        }
        // 6-1 一層一層內插，直到剩兩點
        for (int level = n - 1; level > 1; level--) {
            for (int i = 0; i < level; i++) {
                xs[i] = lerp(xs[i], xs[i + 1], t);
                ys[i] = lerp(ys[i], ys[i + 1], t);
            }
        }
        // 6-2 最後一層：兩點內插 = 點；兩點相減 × 階數 = 導數
        int degree = n - 1;
        double x = lerp(xs[0], xs[1], t);
        double y = lerp(ys[0], ys[1], t);
        double dx = degree * (xs[1] - xs[0]);
        double dy = degree * (ys[1] - ys[0]);
        return new double[]{x, y, dx, dy};
    }

    /**
     * 二階導數 B''(t)：導數控制多邊形 D[i] = n × (P[i+1] − P[i]) 是 n−1 階曲線，
     * 對它再跑一次 de Casteljau 拿到的導數就是 B''(t)
     */
    private static double[] secondDerivative(double[][] points, double t) {
        int degree = points.length - 1;
        if (degree < 2) {
            return new double[]{0.0, 0.0};
        }
        double[][] derivPoints = new double[degree][2];
        for (int i = 0; i < degree; i++) {
            derivPoints[i][0] = degree * (points[i + 1][0] - points[i][0]);
            derivPoints[i][1] = degree * (points[i + 1][1] - points[i][1]);
        }
        double[] d = deCasteljau(derivPoints, t);
        return new double[]{d[2], d[3]};
    }

    // =====================================================================
    // 7. 內部計算：取樣表 / 速度表
    // =====================================================================

    private void buildSampleTable() {
        boolean[] curvatureValid = new boolean[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            double t = (double) i / (sampleCount - 1);
            // 7-1 點與一階導數
            double[] b = deCasteljau(controlPointsMeters, t);
            sampleXMeters[i] = b[0];
            sampleYMeters[i] = b[1];
            double derivNorm = Math.hypot(b[2], b[3]);
            // 7-2 切線與曲率（|B'| 太小時先標記，後面補）
            if (derivNorm > kDegenerateDerivMeters) {
                sampleTangentX[i] = b[2] / derivNorm;
                sampleTangentY[i] = b[3] / derivNorm;
                double[] dd = secondDerivative(controlPointsMeters, t);
                double cross = b[2] * dd[1] - b[3] * dd[0];
                sampleCurvaturePerMeter[i] = cross / (derivNorm * derivNorm * derivNorm);
                curvatureValid[i] = isFinite(sampleCurvaturePerMeter[i]);
            }
            // 7-3 累積弧長（弦長累加）
            if (i == 0) {
                sampleSMeters[i] = 0.0;
            } else {
                sampleSMeters[i] = sampleSMeters[i - 1]
                        + Math.hypot(sampleXMeters[i] - sampleXMeters[i - 1], sampleYMeters[i] - sampleYMeters[i - 1]);
            }
        }
        fillDegenerateSamples(curvatureValid);
    }

    /**
     * |B'| ≈ 0 的取樣點：切線用相鄰取樣點的弦方向，曲率抄最近一個可靠的取樣點
     * 注意：全部都退化（所有點重合）時切線當 +x、曲率 0
     */
    private void fillDegenerateSamples(boolean[] curvatureValid) {
        for (int i = 0; i < sampleCount; i++) {
            if (curvatureValid[i]) {
                continue;
            }
            // 7-4 切線：往後找弦方向，找不到再往前找
            double tx = 0.0;
            double ty = 0.0;
            for (int k = i + 1; k < sampleCount && Math.hypot(tx, ty) < 1e-12; k++) {
                tx = sampleXMeters[k] - sampleXMeters[i];
                ty = sampleYMeters[k] - sampleYMeters[i];
            }
            for (int k = i - 1; k >= 0 && Math.hypot(tx, ty) < 1e-12; k--) {
                tx = sampleXMeters[i] - sampleXMeters[k];
                ty = sampleYMeters[i] - sampleYMeters[k];
            }
            double norm = Math.hypot(tx, ty);
            if (Math.hypot(sampleTangentX[i], sampleTangentY[i]) < 0.5) {
                sampleTangentX[i] = norm > 1e-12 ? tx / norm : 1.0;
                sampleTangentY[i] = norm > 1e-12 ? ty / norm : 0.0;
            }
            // 7-5 曲率：最近的可靠取樣點
            double kappa = 0.0;
            for (int d = 1; d < sampleCount; d++) {
                if (i + d < sampleCount && curvatureValid[i + d]) {
                    kappa = sampleCurvaturePerMeter[i + d];
                    break;
                }
                if (i - d >= 0 && curvatureValid[i - d]) {
                    kappa = sampleCurvaturePerMeter[i - d];
                    break;
                }
            }
            sampleCurvaturePerMeter[i] = kappa;
        }
    }

    /** 速度表（L8）：彎道上限 → 終點 0 → 反向掃描提前減速 */
    private void buildSpeedTable() {
        // 7-6 彎道上限
        for (int i = 0; i < sampleCount; i++) {
            double absKappa = Math.abs(sampleCurvaturePerMeter[i]);
            if (absKappa < kStraightCurvatureRadPerMeter || !(maxLateralAccelMps2 > 0.0)) {
                sampleMaxSpeedMps[i] = Double.POSITIVE_INFINITY;
            } else {
                sampleMaxSpeedMps[i] = Math.sqrt(maxLateralAccelMps2 / absKappa);
            }
        }
        // 7-7 終點要停
        sampleMaxSpeedMps[sampleCount - 1] = 0.0;
        // 7-8 反向掃描：終點 0 往回推，所有值都會變成有限
        double decelMps2 = Math.max(0.0, maxDecelMps2);
        for (int i = sampleCount - 2; i >= 0; i--) {
            double dsMeters = sampleSMeters[i + 1] - sampleSMeters[i];
            double reachableMps = Math.sqrt(sampleMaxSpeedMps[i + 1] * sampleMaxSpeedMps[i + 1]
                    + 2.0 * decelMps2 * dsMeters);
            sampleMaxSpeedMps[i] = Math.min(sampleMaxSpeedMps[i], reachableMps);
        }
    }

    // =====================================================================
    // 8. 工具方法
    // =====================================================================

    /** sMeters 所在的取樣線段 j（sMeters 在 sampleSMeters[j] ~ sampleSMeters[j+1] 之間），二分搜尋 */
    private int segmentIndex(double sMeters) {
        if (!(sMeters > sampleSMeters[0])) {
            return 0;
        }
        if (sMeters >= sampleSMeters[sampleCount - 1]) {
            return sampleCount - 2;
        }
        int lo = 0;
        int hi = sampleCount - 1;
        while (hi - lo > 1) {
            int mid = (lo + hi) >>> 1;
            if (sampleSMeters[mid] <= sMeters) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    /** sMeters 在線段 j 裡的比例 0 ~ 1 */
    private double segmentFraction(int j, double sMeters) {
        double segLengthMeters = sampleSMeters[j + 1] - sampleSMeters[j];
        if (!(segLengthMeters > 0.0)) {
            return 0.0;
        }
        return clamp((sMeters - sampleSMeters[j]) / segLengthMeters, 0.0, 1.0);
    }

    private static double lerp(double a, double b, double f) {
        return a + (b - a) * f;
    }

    private static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
