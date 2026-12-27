package org.firstinspires.ftc.teamcode.Swerve.core.auto;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower.AutoGains;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * 路徑表：把任何形狀的路徑每 1 cm 記一點，每點都有位置、行進方向、車頭朝向、速度上限
 *
 *   - 建立時（Init）全部算好，跑的時候只查表
 *   - 所有資料都用「從起點沿路徑走了多遠」查，叫做 progress（單位 m）
 *   - 原地轉 = 長度 0 的路徑，只有朝向有用
 *
 * 速度表怎麼來（每一點取最小的）：
 *   1. 使用者指定的速度
 *   2. 彎道：√(向心加速度上限 / 彎曲程度)，彎越急越慢
 *   3. 邊走邊轉：轉動也會用掉輪子的速度，而且角速度、角加速度都有上限
 *   4. 從終點往回算：每一點都要來得及煞車
 *
 * 單位：m、rad、m/s
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建立：等距取點
 *   3. 建立：朝向與速度表
 *   4. 查表
 *   5. 最近點
 *   6. 形狀：貝茲（直線 = 只有頭尾兩點的貝茲）、平滑曲線、圓弧
 *   7. 圓角
 *   8. 點串工具：長度、方向、裁切
 */
public final class SampledPath {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 鎖死的小參數（不調）
    private static final int kPointsPerShape = 400;           // 每個形狀先切成幾小段
    private static final double kSpacingMeters = 0.01;        // 單位 m：每隔多遠記一點
    private static final double kMinSpeedMps = 0.10;          // 單位 m/s：再急的彎也不會低於這個速度
    private static final double kMaxSharpTurnRad = Math.toRadians(120.0);   // 單位 rad：2 cm 內轉超過這麼多 = 掉頭
    private static final double kHeadingSmoothMeters = 0.15;  // 單位 m：車頭開始轉、停止轉的地方，前後這麼長慢慢變化
    private static final double kWheelSpeedBudgetMps =        // 單位 m/s：只用可達速度的 85%，留一點給修正
            DriveConstants.kMaxAchievableSpeedMps * 0.85;

    // 1-2 每一點的資料（長度都是 count）
    final int count;
    final double lengthMeters;
    private final double stepMeters;      // 實際間距 ≈ kSpacingMeters，剛好能整除全長
    final double[] xMeters;
    final double[] yMeters;
    final double[] tangentRad;            // 行進方向（連續值，不會從 π 跳到 −π）
    private final double[] curvature;     // 彎曲程度 = 1 / 半徑，單位 1/m
    double[] headingRad;                  // 車頭朝向（連續值）
    private double[] headingRate;         // 每走 1 m 車頭轉多少，單位 rad/m
    private double[] maxSpeedMps;         // 速度表
    double topSpeedMps = 0.0;             // 速度表裡最快的速度：往路徑靠時也不能超過

    // =====================================================================
    // 2. 建立：等距取點
    // =====================================================================

    /** @param points 很密的點串 {x, y}，單位 m（第 6 區產生） */
    SampledPath(double[][] points) {
        // 2-1 決定要取幾點
        lengthMeters = length(points);
        count = Math.max(2, (int) Math.ceil(lengthMeters / kSpacingMeters) + 1);
        stepMeters = lengthMeters / (count - 1);

        // 2-2 位置
        xMeters = new double[count];
        yMeters = new double[count];
        double[][] samples = resample(points, 0.0, lengthMeters, count);
        for (int i = 0; i < count; i++) {
            xMeters[i] = samples[i][0];
            yMeters[i] = samples[i][1];
        }

        // 2-3 行進方向：用前後兩點連線的方向
        tangentRad = new double[count];
        for (int i = 0; i < count; i++) {
            int before = Math.max(0, i - 1), after = Math.min(count - 1, i + 1);
            double raw = Math.atan2(yMeters[after] - yMeters[before], xMeters[after] - xMeters[before]);
            tangentRad[i] = i == 0 ? raw : tangentRad[i - 1] + SwerveMath.angleWrapRad(raw - tangentRad[i - 1]);
            // ! 2 cm 內掉頭（原路折返、髮夾彎）：車子開到那裡會卡住，所以 INIT 就要報錯
            if (i >= 2 && Math.abs(tangentRad[i] - tangentRad[i - 2]) > kMaxSharpTurnRad) {
                throw new IllegalArgumentException(String.format(Locale.US,
                        "路徑在 (%.0f, %.0f) in 突然掉頭，車子轉不過去。請在那裡拆成兩段（可以用 passThrough() 接）",
                        DistanceUnit.METER.toInches(xMeters[i]), DistanceUnit.METER.toInches(yMeters[i])));
            }
        }
        curvature = slope(tangentRad);
    }

    /** 表格的斜率：每走 1 m 變化多少 */
    private double[] slope(double[] table) {
        double[] result = new double[count];
        if (stepMeters <= 0.0) return result;
        for (int i = 0; i < count; i++) {
            int before = Math.max(0, i - 1), after = Math.min(count - 1, i + 1);
            result[i] = (table[after] - table[before]) / ((after - before) * stepMeters);
        }
        return result;
    }

    // =====================================================================
    // 3. 建立：朝向與速度表
    // =====================================================================

    /**
     * 填入每一點的朝向與使用者速度上限，並算出速度表
     *
     * @param headingRad    每一點的車頭朝向（連續值）
     * @param speedLimitMps 每一點使用者指定的速度上限
     */
    void setHeadingAndSpeed(double[] headingRad, double[] speedLimitMps, AutoGains gains) {
        // * 「20% 以前不轉、之後馬上轉」實際上做不到，車頭會落後 50° 以上：先把轉折處修圓
        this.headingRad = smooth(headingRad);
        headingRate = slope(this.headingRad);
        double[] rateChange = slope(headingRate);
        maxSpeedMps = new double[count];

        // 3-1 每一點自己的上限
        for (int i = 0; i < count; i++) {
            double turnPerMeter = Math.abs(headingRate[i]);
            double bend = Math.abs(curvature[i]);
            double speed = Math.min(speedLimitMps[i],
                    kWheelSpeedBudgetMps / (1.0 + DriveConstants.kDriveBaseRadiusMeters * turnPerMeter));
            if (bend > 1e-3) speed = Math.min(speed, Math.sqrt(gains.maxLateralAccelMps2 / bend));
            if (turnPerMeter > 1e-3) {
                speed = Math.min(speed, AutoConstants.kMaxAngularSpeedRadiansPerSecond / turnPerMeter);
            }
            // 開始轉、停止轉：角加速度 = 速度² × 轉彎率的變化
            double change = Math.abs(rateChange[i]);
            if (change > 1e-3) {
                speed = Math.min(speed, Math.sqrt(AutoConstants.kMaxAngularAccelerationRadiansPerSecondSquared / change));
            }
            maxSpeedMps[i] = Math.max(speed, kMinSpeedMps);
            topSpeedMps = Math.max(topSpeedMps, maxSpeedMps[i]);
        }

        // 3-2 從終點往回：後一點的速度 + 這 1 cm 來得及煞掉的量
        maxSpeedMps[count - 1] = 0.0;
        for (int i = count - 2; i >= 0; i--) {
            double decel = limitByTurning(gains.maxDecelMps2, i);
            maxSpeedMps[i] = Math.min(maxSpeedMps[i],
                    Math.sqrt(maxSpeedMps[i + 1] * maxSpeedMps[i + 1] + 2.0 * decel * stepMeters));
        }
    }

    /** 每一點換成前後的平均；越靠近頭尾範圍越小，所以起點、終點的角度不變 */
    private double[] smooth(double[] table) {
        int range = stepMeters > 0.0 ? (int) Math.round(kHeadingSmoothMeters / stepMeters) : 0;
        double[] result = new double[count];
        for (int i = 0; i < count; i++) {
            int half = Math.min(range, Math.min(i, count - 1 - i));
            for (int j = i - half; j <= i + half; j++) result[i] += table[j] / (2 * half + 1);
        }
        return result;
    }

    /** 邊走邊轉時，沿路徑加減速會帶著車頭一起加減速，不能超過角加速度上限 */
    private double limitByTurning(double accelMps2, int i) {
        double turnPerMeter = Math.abs(headingRate[i]);
        return turnPerMeter < 1e-3 ? accelMps2 : Math.min(accelMps2,
                AutoConstants.kMaxAngularAccelerationRadiansPerSecondSquared / turnPerMeter);
    }

    // =====================================================================
    // 4. 查表
    // =====================================================================

    /** 查 progress 處的值（兩點之間取比例） */
    private double lookUp(double[] table, double progressMeters) {
        if (stepMeters <= 0.0) return table[count - 1];
        double position = SwerveMath.clamp(progressMeters / stepMeters, 0.0, count - 1.0);
        int i = Math.min((int) position, count - 2);
        return table[i] + (table[i + 1] - table[i]) * (position - i);
    }

    public double getX(double progressMeters) {
        return lookUp(xMeters, progressMeters);
    }

    public double getY(double progressMeters) {
        return lookUp(yMeters, progressMeters);
    }

    double getTangentRad(double progressMeters) {
        return lookUp(tangentRad, progressMeters);
    }

    public double getHeadingRad(double progressMeters) {
        return lookUp(headingRad, progressMeters);
    }

    /** 每走 1 m 車頭轉多少 (rad/m) */
    double getHeadingRate(double progressMeters) {
        return lookUp(headingRate, progressMeters);
    }

    public double getMaxSpeedMps(double progressMeters) {
        return lookUp(maxSpeedMps, progressMeters);
    }

    /** 這個位置的加減速度上限（邊走邊轉時會比 limitMps2 低） */
    double getAccelLimitMps2(double limitMps2, double progressMeters) {
        int i = stepMeters <= 0.0 ? 0 : (int) SwerveMath.clamp(progressMeters / stepMeters, 0.0, count - 1.0);
        return limitByTurning(limitMps2, i);
    }

    /** 起點的行進方向 (rad)，等待時預先轉輪子用 */
    public double getStartTangentRad() {
        return tangentRad[0];
    }

    /** 終點的行進方向 (rad)，算「衝過頭多少」用 */
    public double getEndTangentRad() {
        return tangentRad[count - 1];
    }

    public double getLengthMeters() {
        return lengthMeters;
    }

    /** 照速度表跑完需要的時間 (s)，段逾時用 */
    double getPlannedSec(double maxAccelMps2) {
        double sec = 0.0, speed = 0.0;
        for (int i = 0; i + 1 < count; i++) {
            double accel = limitByTurning(maxAccelMps2, i);
            double next = Math.min(Math.sqrt(speed * speed + 2.0 * accel * stepMeters),
                    Math.max(maxSpeedMps[i + 1], 0.05));
            sec += 2.0 * stepMeters / Math.max(speed + next, 0.02);
            speed = next;
        }
        return sec;
    }

    // =====================================================================
    // 5. 最近點
    // =====================================================================

    /**
     * 車子現在走到路徑的哪裡：從上一圈的位置往前後找，走到最近的那一點
     * * 只在附近找，路徑繞回來很靠近時也不會跳到另一段
     * * 可以往回走，被推回去時會重新走一次
     */
    double findProgress(double x, double y, double lastProgressMeters) {
        if (stepMeters <= 0.0) return 0.0;
        int i = (int) Math.round(SwerveMath.clamp(lastProgressMeters / stepMeters, 0.0, count - 1.0));
        while (i < count - 1 && squaredDistance(i + 1, x, y) < squaredDistance(i, x, y)) i++;
        while (i > 0 && squaredDistance(i - 1, x, y) < squaredDistance(i, x, y)) i--;
        // 再加上「超過這一點多少」，進度才會連續，不會一格一格跳
        double along = (x - xMeters[i]) * Math.cos(tangentRad[i]) + (y - yMeters[i]) * Math.sin(tangentRad[i]);
        return SwerveMath.clamp(i * stepMeters + SwerveMath.clamp(along, -stepMeters, stepMeters), 0.0, lengthMeters);
    }

    private double squaredDistance(int i, double x, double y) {
        double dx = x - xMeters[i], dy = y - yMeters[i];
        return dx * dx + dy * dy;
    }

    // =====================================================================
    // 6. 形狀：都變成一串很密的點 {x, y}，單位 m
    // =====================================================================

    /** 貝茲曲線：第一點是起點、最後一點是終點、中間是控制點（曲線不會經過控制點） */
    static double[][] bezier(double[][] controls) {
        double[][] points = new double[kPointsPerShape + 1][];
        for (int k = 0; k <= kPointsPerShape; k++) {
            double t = (double) k / kPointsPerShape;
            // 相鄰兩點一直取中間點，直到只剩一點（De Casteljau 演算法）
            double[][] work = new double[controls.length][];
            for (int i = 0; i < controls.length; i++) work[i] = controls[i].clone();
            for (int remaining = controls.length - 1; remaining > 0; remaining--) {
                for (int i = 0; i < remaining; i++) {
                    work[i][0] += (work[i + 1][0] - work[i][0]) * t;
                    work[i][1] += (work[i + 1][1] - work[i][1]) * t;
                }
            }
            points[k] = work[0];
        }
        return points;
    }

    /** 平滑曲線：依序通過每一個點，經過每點的方向 = 前後兩段方向的加權平均 */
    static double[][] spline(double[][] waypoints) {
        int n = waypoints.length;
        if (n == 2) return bezier(waypoints);

        // 6-1 每一段的長度與方向（slope 是單位長度的位移）
        double[] length = new double[n - 1];
        double[][] slope = new double[n - 1][2];
        for (int i = 0; i < n - 1; i++) {
            length[i] = Math.max(1e-6, distance(waypoints[i], waypoints[i + 1]));
            for (int axis = 0; axis < 2; axis++) {
                slope[i][axis] = (waypoints[i + 1][axis] - waypoints[i][axis]) / length[i];
            }
        }

        // 6-2 每個點的方向：短的那一段影響比較大，曲線才不會甩出去
        double[][] tangent = new double[n][2];
        for (int axis = 0; axis < 2; axis++) {
            for (int i = 1; i < n - 1; i++) {
                tangent[i][axis] = (slope[i - 1][axis] * length[i] + slope[i][axis] * length[i - 1])
                        / (length[i - 1] + length[i]);
            }
            tangent[0][axis] = 1.5 * slope[0][axis] - 0.5 * tangent[1][axis];
            tangent[n - 1][axis] = 1.5 * slope[n - 2][axis] - 0.5 * tangent[n - 2][axis];
        }

        // 6-3 每一段都是一條三次貝茲，頭尾方向相同，接起來就是平滑的
        List<double[]> points = new ArrayList<>();
        points.add(waypoints[0].clone());
        for (int i = 0; i < n - 1; i++) {
            double[][] piece = bezier(new double[][]{
                    waypoints[i],
                    offset(waypoints[i], tangent[i], length[i] / 3.0),
                    offset(waypoints[i + 1], tangent[i + 1], -length[i] / 3.0),
                    waypoints[i + 1]});
            points.addAll(Arrays.asList(piece).subList(1, piece.length));
        }
        return points.toArray(new double[0][]);
    }

    /** 圓弧：從 start 經過 via 到 end；三點幾乎在一直線上就當成直線 */
    static double[][] arc(double[] start, double[] via, double[] end) {
        // 6-4 三點定圓：以 start 為原點求圓心
        double bx = via[0] - start[0], by = via[1] - start[1];
        double cx = end[0] - start[0], cy = end[1] - start[1];
        double cross = 2.0 * (bx * cy - by * cx);
        if (Math.abs(cross) < 1e-6) return bezier(new double[][]{start, end});
        double b2 = bx * bx + by * by, c2 = cx * cx + cy * cy;
        double centerX = start[0] + (cy * b2 - by * c2) / cross;
        double centerY = start[1] + (bx * c2 - cx * b2) / cross;
        double radius = Math.hypot(start[0] - centerX, start[1] - centerY);

        // 6-5 從起點角度沿「會經過 via」的方向掃到終點角度
        double direction = Math.signum(cross);   // +1 逆時針、−1 順時針
        double startRad = Math.atan2(start[1] - centerY, start[0] - centerX);
        double sweepRad = Math.atan2(end[1] - centerY, end[0] - centerX) - startRad;
        while (sweepRad * direction <= 0) sweepRad += direction * 2.0 * Math.PI;
        // ! 中間點和終點寫反時會變成一個大圓，車子會衝出場外
        if (Math.abs(sweepRad) > Math.toRadians(300.0)) {
            throw new IllegalArgumentException("圓弧幾乎繞了一整圈，中間點和終點可能寫反了：arc(中間點 x, y, 終點 x, y)");
        }
        double[][] points = new double[kPointsPerShape + 1][];
        for (int k = 0; k <= kPointsPerShape; k++) {
            double angleRad = startRad + sweepRad * k / kPointsPerShape;
            points[k] = new double[]{centerX + radius * Math.cos(angleRad), centerY + radius * Math.sin(angleRad)};
        }
        return points;
    }

    // =====================================================================
    // 7. 圓角
    // =====================================================================

    /** 兩段之間要轉多少 (rad，0 ~ π)：0 = 直直接下去，π = 原路折返 */
    static double cornerRad(double[][] before, double[][] after) {
        return Math.abs(SwerveMath.angleWrapRad(startDirectionRad(after) - endDirectionRad(before)));
    }

    /** 圓角：從 before 的終點平滑接到 after 的起點（頭尾方向都對得上，形狀接近圓弧） */
    static double[][] roundCorner(double[][] before, double[][] after) {
        double inRad = endDirectionRad(before), outRad = startDirectionRad(after);
        double turnRad = cornerRad(before, after);
        double[] from = before[before.length - 1], to = after[0];
        // 把手長度：讓三次貝茲最接近圓弧的標準公式
        double handle = distance(from, to) * (4.0 / 3.0) * Math.tan(turnRad / 4.0)
                / (2.0 * Math.sin(turnRad / 2.0));
        return bezier(new double[][]{
                from,
                {from[0] + handle * Math.cos(inRad), from[1] + handle * Math.sin(inRad)},
                {to[0] - handle * Math.cos(outRad), to[1] - handle * Math.sin(outRad)},
                to});
    }

    // =====================================================================
    // 8. 點串工具：長度、方向、裁切
    // =====================================================================

    /** 總長 (m) */
    static double length(double[][] points) {
        double sum = 0.0;
        for (int i = 1; i < points.length; i++) sum += distance(points[i - 1], points[i]);
        return sum;
    }

    /** 沿點串等距取 count 個點，從距離 fromMeters 取到 toMeters */
    static double[][] resample(double[][] points, double fromMeters, double toMeters, int count) {
        double[][] result = new double[count][];
        int segment = 0;
        double passed = 0.0;   // 走到 points[segment] 時的距離
        for (int k = 0; k < count; k++) {
            double target = fromMeters + (toMeters - fromMeters) * k / (count - 1);
            while (segment < points.length - 2
                    && passed + distance(points[segment], points[segment + 1]) < target) {
                passed += distance(points[segment], points[segment + 1]);
                segment++;
            }
            double[] a = points[segment], b = points[segment + 1];
            double part = distance(a, b);
            double fraction = part > 0 ? SwerveMath.clamp((target - passed) / part, 0.0, 1.0) : 0.0;
            result[k] = new double[]{a[0] + fraction * (b[0] - a[0]), a[1] + fraction * (b[1] - a[1])};
        }
        return result;
    }

    /** 頭尾各裁掉一段（給圓角用） */
    static double[][] trim(double[][] points, double startTrimMeters, double endTrimMeters) {
        return resample(points, startTrimMeters, length(points) - endTrimMeters, kPointsPerShape + 1);
    }

    /** 起點的行進方向 (rad) */
    static double startDirectionRad(double[][] points) {
        int i = 0;
        while (i < points.length - 2 && distance(points[i], points[i + 1]) < 1e-9) i++;
        return Math.atan2(points[i + 1][1] - points[i][1], points[i + 1][0] - points[i][0]);
    }

    /** 終點的行進方向 (rad) */
    static double endDirectionRad(double[][] points) {
        int i = points.length - 2;
        while (i > 0 && distance(points[i], points[i + 1]) < 1e-9) i--;
        return Math.atan2(points[i + 1][1] - points[i][1], points[i + 1][0] - points[i][0]);
    }

    private static double distance(double[] a, double[] b) {
        return Math.hypot(b[0] - a[0], b[1] - a[1]);
    }

    private static double[] offset(double[] point, double[] direction, double meters) {
        return new double[]{point[0] + direction[0] * meters, point[1] + direction[1] * meters};
    }
}
