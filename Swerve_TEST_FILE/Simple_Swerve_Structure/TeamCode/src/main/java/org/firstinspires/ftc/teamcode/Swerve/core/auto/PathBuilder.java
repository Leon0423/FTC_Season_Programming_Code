package org.firstinspires.ftc.teamcode.Swerve.core.auto;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower.AutoGains;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * 路徑建立工具：一段一段接起來，最後 build()
 *
 * 座標：Pedro 場地座標（in、deg，逆時針為正，0° = 朝 +x），可直接從 Pedro Visualizer 抄點
 *
 * <pre>
 *   new PathBuilder(8, 64, 0, gains)
 *       .line(32, 64).passThrough()                              // 直線，不停車接下一段
 *       .curve(new double[][]{{48, 64}}, 48, 88).heading(90)     // 貝茲曲線，邊走邊轉到 90°
 *       .then(action("放置", 0.5, () -> claw.open()))            // 停車後做動作，再等 0.5 s
 *       .turn(180)                                               // 原地轉
 *       .build();
 * </pre>
 * action(...) 是 Swerve_PoseAuto 裡的小方法；別的檔要寫 new PathSegment.Action("放置", 0.5, () -> claw.open())
 *
 * 一段要選的東西（每段先寫形狀，後面接想要的設定，順序不拘）：
 *   形狀   line 直線、curve 貝茲曲線、spline 通過每一點的平滑曲線、arc 圓弧、turn 原地轉
 *   朝向   不寫 = 維持上一段的角度
 *          heading 走到終點時轉到這個角度、headingAt 在途中指定位置轉到指定角度
 *          tangent 車頭朝前進方向、tangentReversed 車尾朝前進方向、facePoint 一直看著某一點
 *   速度   speed（不寫 = AutoConstants.kDefaultSegmentSpeedMps）
 *   串接   不寫 = 到終點停穩；passThrough = 不停車
 *   動作   then（一段只能寫一個）
 *
 * 寫錯會在 INIT 直接報錯：原路折返（要拆成兩段）、圓弧超過 300°、then 寫兩次、
 *                         換段時車頭要突然跳超過 15°（例如前一段朝 0°，下一段寫 tangentReversed）
 *
 * ! 圓弧的中間點和終點寫反不一定會報錯，車子會繞遠的那一邊：先在模擬器看一次路線
 *
 * passThrough 怎麼過彎：
 *   轉角 ≤ 120°：自動變成圓角，車子不會經過角落本身（90° 轉角大約少走 2.5 in）
 *                一定要經過那一點就不要用 passThrough，或改用 spline
 *   轉角 > 120°：在角落停下來、轉好輪子就走，不等停穩
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 形狀
 *   4. 朝向
 *   5. 速度、串接、動作
 *   6. build：組合成 PathSegment
 *   7. 工具方法
 *   8. 內部類別 Piece
 */
public final class PathBuilder {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 鎖死的小參數（不調）
    private static final double kCornerTrimMeters = DistanceUnit.INCH.toMeters(6.0);   // 圓角從角落前後各多遠開始
    private static final double kMaxRoundCornerRad = Math.toRadians(120.0);            // 超過就停下來轉輪子
    private static final double kStraightRad = Math.toRadians(2.0);                    // 比這小就當成直直接下去
    private static final double kMaxStartTurnRad = Math.toRadians(15.0);               // 換段時車頭最多可以跳多少
    private static final double kFacePointMinMeters = 0.03;                            // 離 facePoint 這麼近就不再重算朝向

    // 1-2 狀態
    private final AutoGains gains;
    private final Pose2d startPose;                        // 單位 m / rad
    private final List<Piece> pieces = new ArrayList<>();
    private double[] lastPoint;                            // 目前接到哪裡 {x, y}，單位 m

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /**
     * @param startXInches    起點 x (in)
     * @param startYInches    起點 y (in)
     * @param startHeadingDeg 起點車頭角度 (deg)
     * @param gains           算速度表用
     */
    public PathBuilder(double startXInches, double startYInches, double startHeadingDeg, AutoGains gains) {
        this.gains = gains;
        lastPoint = toMeters(startXInches, startYInches);
        startPose = new Pose2d(lastPoint[0], lastPoint[1],
                Math.toRadians(requireFinite(startHeadingDeg)));
    }

    /** 起點 (m / rad)，給 resetOdometry 用 */
    public Pose2d getStartPose() {
        return startPose;
    }

    // =====================================================================
    // 3. 形狀（起點都是上一段的終點）
    // =====================================================================

    /** 直線到 (x, y) */
    public PathBuilder line(double xInches, double yInches) {
        double[] end = toMeters(xInches, yInches);
        // 終點就是現在的位置 → 原地轉
        if (Math.hypot(end[0] - lastPoint[0], end[1] - lastPoint[1]) < 1e-6) return addTurn();
        return add("直線", SampledPath.bezier(new double[][]{lastPoint, end}));
    }

    /** 直線到 (x, y)，走到時車頭轉到 headingDeg */
    public PathBuilder line(double xInches, double yInches, double headingDeg) {
        return line(xInches, yInches).heading(headingDeg);
    }

    /** 直線到 (x, y)，走到時車頭轉到 headingDeg，並指定速度 (m/s) */
    public PathBuilder line(double xInches, double yInches, double headingDeg, double speedMps) {
        return line(xInches, yInches, headingDeg).speed(speedMps);
    }

    /**
     * 貝茲曲線到 (x, y)
     *
     * @param controlsInches 中間的控制點 {{x, y}, ...}，照 Pedro Visualizer 的順序抄（不含起點、終點）
     */
    public PathBuilder curve(double[][] controlsInches, double xInches, double yInches) {
        return add("曲線", SampledPath.bezier(join(controlsInches, xInches, yInches)));
    }

    /** 貝茲曲線到 (x, y)，走到時車頭轉到 headingDeg */
    public PathBuilder curve(double[][] controlsInches, double xInches, double yInches, double headingDeg) {
        return curve(controlsInches, xInches, yInches).heading(headingDeg);
    }

    /** 貝茲曲線到 (x, y)，走到時車頭轉到 headingDeg，並指定速度 (m/s) */
    public PathBuilder curve(double[][] controlsInches, double xInches, double yInches,
                             double headingDeg, double speedMps) {
        return curve(controlsInches, xInches, yInches, headingDeg).speed(speedMps);
    }

    /** 平滑曲線：依序通過 waypointsInches 的每一點，最後到 (x, y) */
    public PathBuilder spline(double[][] waypointsInches, double xInches, double yInches) {
        return add("平滑曲線", SampledPath.spline(join(waypointsInches, xInches, yInches)));
    }

    /** 圓弧：經過 (viaX, viaY) 到 (x, y) */
    public PathBuilder arc(double viaXInches, double viaYInches, double xInches, double yInches) {
        return add("圓弧", SampledPath.arc(lastPoint, toMeters(viaXInches, viaYInches), toMeters(xInches, yInches)));
    }

    /** 原地轉到 headingDeg（走最短的那一邊） */
    public PathBuilder turn(double headingDeg) {
        return addTurn().heading(headingDeg);
    }

    // =====================================================================
    // 4. 朝向（設定最後一段）
    // =====================================================================

    /** 走到終點時車頭轉到 headingDeg，途中照走過的距離慢慢轉；跟上一段一樣就是整段維持 */
    public PathBuilder heading(double headingDeg) {
        return headingAt(new double[][]{{1.0, headingDeg}});
    }

    /**
     * 在途中指定位置轉到指定角度
     *
     * @param progressAndDeg {{走了幾成 0 ~ 1, 角度 deg}, ...}，例如 {{0.2, 0}, {0.6, 90}} = 20% 前維持 0°，60% 時轉到 90°
     */
    public PathBuilder headingAt(double[][] progressAndDeg) {
        for (double[] point : progressAndDeg) requireFinite(point[1]);
        lastPiece().headingMode = HeadingMode.POINTS;
        lastPiece().headingPoints = progressAndDeg;
        return this;
    }

    /** 車頭一直朝前進方向 */
    public PathBuilder tangent() {
        lastPiece().headingMode = HeadingMode.TANGENT;
        return this;
    }

    /** 車尾一直朝前進方向（倒著開） */
    public PathBuilder tangentReversed() {
        lastPiece().headingMode = HeadingMode.TANGENT_REVERSED;
        return this;
    }

    /** 車頭一直看著 (x, y) */
    public PathBuilder facePoint(double xInches, double yInches) {
        lastPiece().headingMode = HeadingMode.FACE_POINT;
        lastPiece().facePoint = toMeters(xInches, yInches);
        return this;
    }

    // =====================================================================
    // 5. 速度、串接、動作（設定最後一段）
    // =====================================================================

    /** 這段最快多快 (m/s)；有效範圍約 0.1 ~ 極速的 85%，超出範圍會自動夾住 */
    public PathBuilder speed(double speedMps) {
        lastPiece().speedMps = requirePositive(speedMps);
        return this;
    }

    /** 到這段終點不停車，直接接下一段 */
    public PathBuilder passThrough() {
        lastPiece().passThrough = true;
        return this;
    }

    /** 不停車接下一段，經過接點時最快 speedMps (m/s) */
    public PathBuilder passThrough(double speedMps) {
        lastPiece().passSpeedMps = requirePositive(speedMps);
        return passThrough();
    }

    /** 到這段終點要做的動作；接在 passThrough() 的段 = 經過時做（車子還在跑，動作不能等待） */
    public PathBuilder then(PathSegment.Action action) {
        // ! 後面的會蓋掉前面的，而且不會有任何提示，所以直接報錯
        if (lastPiece().action != null) {
            throw new IllegalStateException("第 " + pieces.size() + " 段寫了兩個 then()，一段只能有一個動作，請合成一個");
        }
        lastPiece().action = action;
        return this;
    }

    /** 簡單寫法：沒有名稱、不等待的動作 */
    public PathBuilder then(Runnable body) {
        return then(new PathSegment.Action("動作", 0.0, body));
    }

    // =====================================================================
    // 6. build：組合成 PathSegment
    // =====================================================================

    /** 不停車的相鄰段合成一個 PathSegment，並算好路徑表與速度表 */
    public List<PathSegment> build() {
        List<PathSegment> segments = new ArrayList<>();
        List<Piece> group = new ArrayList<>();   // 目前合在一起的幾段
        double headingRad = startPose.getHeading();
        for (int i = 0; i < pieces.size(); i++) {
            Piece piece = pieces.get(i);
            Piece next = i + 1 < pieces.size() ? pieces.get(i + 1) : null;
            requireNoWaitWhenPassing(piece, i + 1);
            group.add(piece);

            // 6-1 可以不停車接下去 → 先不收尾
            boolean pass = piece.passThrough && next != null;
            if (pass && !piece.isTurn && !next.isTurn
                    && SampledPath.cornerRad(piece.points, next.points) <= kMaxRoundCornerRad) continue;

            // 6-2 這裡要停車 → 收成一個 PathSegment
            PathSegment segment = buildGroup(group, headingRad, !pass);
            segments.add(segment);
            headingRad = segment.path.headingRad[segment.path.count - 1];
            group = new ArrayList<>();
        }
        return segments;
    }

    /** 把 group 裡的幾段接成一條路徑 */
    private PathSegment buildGroup(List<Piece> group, double startHeadingRad, boolean settle) {
        // 6-3 接起來：角落換成圓角，並記下每一段結束在多遠的地方
        double[] endMeters = new double[group.size()];
        SampledPath path = new SampledPath(connect(group, endMeters));

        // 6-4 每一點的朝向與速度上限
        double[] headingRad = new double[path.count];
        double[] speedLimitMps = new double[path.count];
        double lastHeadingRad = startHeadingRad;
        double pieceStartRad = startHeadingRad;   // 這一段開始時的朝向
        int k = 0;                                // 現在是第幾段
        int checked = -1;                         // 已經檢查過開頭車頭的那一段
        for (int i = 0; i < path.count; i++) {
            double progress = path.lengthMeters * i / (path.count - 1);
            while (k < group.size() - 1 && progress > endMeters[k]) {
                k++;
                pieceStartRad = lastHeadingRad;
            }
            Piece piece = group.get(k);
            double startMeters = k == 0 ? 0.0 : endMeters[k - 1];
            double pieceLength = endMeters[k] - startMeters;
            double fraction = pieceLength > 0 ? (progress - startMeters) / pieceLength : 1.0;
            double raw = piece.headingAtRad(fraction, pieceStartRad,
                    path.xMeters[i], path.yMeters[i], path.tangentRad[i]);
            // ! 站在 facePoint 那一點上時算不出方向，維持前一個角度（否則車子會在終點突然甩頭）
            if (piece.headingMode == HeadingMode.FACE_POINT && Math.hypot(piece.facePoint[0] - path.xMeters[i],
                    piece.facePoint[1] - path.yMeters[i]) < kFacePointMinMeters) raw = lastHeadingRad;
            if (k != checked) requireSmallStartTurn(piece, raw, lastHeadingRad, k > 0);
            checked = k;
            lastHeadingRad += SwerveMath.angleWrapRad(raw - lastHeadingRad);
            headingRad[i] = lastHeadingRad;
            speedLimitMps[i] = piece.speedMps;
            // 接點前後 1 cm 內不能超過 passThrough(速度)
            for (int joint = 0; joint < group.size() - 1; joint++) {
                if (Math.abs(progress - endMeters[joint]) <= 0.01) {
                    speedLimitMps[i] = Math.min(speedLimitMps[i], group.get(joint).passSpeedMps);
                }
            }
        }
        path.setHeadingAndSpeed(headingRad, speedLimitMps, gains);

        // 6-5 路點動作、終點
        List<PathSegment.Waypoint> waypoints = new ArrayList<>();
        for (int i = 0; i < group.size() - 1; i++) {
            if (group.get(i).action != null) {
                waypoints.add(new PathSegment.Waypoint(endMeters[i], group.get(i).action));
            }
        }
        Piece last = group.get(group.size() - 1);
        Pose2d target = new Pose2d(path.xMeters[path.count - 1], path.yMeters[path.count - 1],
                SwerveMath.angleWrapRad(lastHeadingRad));
        return new PathSegment(describe(group, target), path, target, settle, last.action, waypoints);
    }

    /** 把幾段的點接成一串；endMeters[i] 填入第 i 段結束時走了多遠（圓角算到中間） */
    private static double[][] connect(List<Piece> group, double[] endMeters) {
        List<double[]> all = new ArrayList<>();
        double total = 0.0;
        double startTrim = 0.0;
        double[][] previous = null;
        for (int i = 0; i < group.size(); i++) {
            // 6-6 跟下一段的轉角太大才需要裁掉一點、換成圓角
            double[][] points = group.get(i).points;
            double endTrim = 0.0;
            if (i + 1 < group.size()
                    && SampledPath.cornerRad(points, group.get(i + 1).points) > kStraightRad) {
                double shorter = Math.min(SampledPath.length(points), SampledPath.length(group.get(i + 1).points));
                endTrim = Math.min(kCornerTrimMeters, 0.45 * shorter);
            }
            if (startTrim + endTrim > 0.0) points = SampledPath.trim(points, startTrim, endTrim);

            // 6-7 先接圓角，再接這一段
            if (startTrim > 0.0) {
                double[][] corner = SampledPath.roundCorner(previous, points);
                double cornerLength = SampledPath.length(corner);
                endMeters[i - 1] = total + cornerLength / 2.0;
                total += cornerLength;
                all.addAll(Arrays.asList(corner));
            }
            total += SampledPath.length(points);
            endMeters[i] = total;
            all.addAll(Arrays.asList(points));
            previous = points;
            startTrim = endTrim;
        }
        return all.toArray(new double[0][]);
    }

    // =====================================================================
    // 7. 工具方法
    // =====================================================================

    private PathBuilder add(String name, double[][] points) {
        Piece piece = new Piece();
        piece.name = name;
        piece.points = points;
        pieces.add(piece);
        lastPoint = points[points.length - 1];
        return this;
    }

    private PathBuilder addTurn() {
        add("原地轉", new double[][]{lastPoint, lastPoint});
        lastPiece().isTurn = true;
        return this;
    }

    private Piece lastPiece() {
        if (pieces.isEmpty()) {
            throw new IllegalStateException("要先寫形狀（line、curve、spline、arc、turn），後面才能接設定");
        }
        return pieces.get(pieces.size() - 1);
    }

    /** 起點 + 中間點 + 終點，全部換成 m */
    private double[][] join(double[][] middleInches, double xInches, double yInches) {
        double[][] points = new double[middleInches.length + 2][];
        points[0] = lastPoint;
        for (int i = 0; i < middleInches.length; i++) {
            points[i + 1] = toMeters(middleInches[i][0], middleInches[i][1]);
        }
        points[points.length - 1] = toMeters(xInches, yInches);
        return points;
    }

    /** in → m（位置只在這裡換算一次） */
    private static double[] toMeters(double xInches, double yInches) {
        return new double[]{DistanceUnit.INCH.toMeters(requireFinite(xInches)),
                DistanceUnit.INCH.toMeters(requireFinite(yInches))};
    }

    /** 畫面顯示的文字，例如「直線＋曲線到 (48, 24)」、「原地轉到 90°」 */
    private static String describe(List<Piece> group, Pose2d target) {
        StringBuilder names = new StringBuilder();
        for (Piece piece : group) names.append(names.length() == 0 ? "" : "＋").append(piece.name);
        if (group.get(0).isTurn) {
            return names + "到 " + Math.round(Math.toDegrees(target.getHeading())) + "°";
        }
        return names + "到 (" + Math.round(DistanceUnit.METER.toInches(target.getX())) + ", "
                + Math.round(DistanceUnit.METER.toInches(target.getY())) + ")";
    }

    private static double requireFinite(double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            throw new IllegalArgumentException("路徑裡有不是數字的值：" + value);
        }
        return value;
    }

    private static double requirePositive(double speedMps) {
        if (!(speedMps > 0.0)) throw new IllegalArgumentException("速度必須大於 0：" + speedMps);
        return speedMps;
    }

    /** 不停車就不能等待：等待期間車子還在跑 */
    private static void requireNoWaitWhenPassing(Piece piece, int number) {
        if (piece.passThrough && piece.action != null && piece.action.waitSec > 0.0) {
            throw new IllegalArgumentException("第 " + number + " 段（" + piece.name + "）的動作「"
                    + piece.action.name + "」要等 " + piece.action.waitSec
                    + " 秒，但這段寫了 passThrough() 不停車。請拿掉 passThrough()，或把等待秒數改成 0");
        }
    }

    /** 起步時車頭要先對好，不然會一邊走一邊大轉，路線會歪 */
    private static void requireSmallStartTurn(Piece piece, double wantedRad, double startHeadingRad, boolean joined) {
        double turnRad = SwerveMath.angleWrapRad(wantedRad - startHeadingRad);
        if (!piece.isTurn && Math.abs(turnRad) > kMaxStartTurnRad) {
            throw new IllegalArgumentException(String.format(Locale.US,
                    "「%s」一開始車頭要朝 %.0f°，但現在是 %.0f°。%s", piece.name,
                    Math.toDegrees(SwerveMath.angleWrapRad(wantedRad)),
                    Math.toDegrees(SwerveMath.angleWrapRad(startHeadingRad)),
                    joined ? "不停車來不及轉：讓上一段先轉好（例如加 .heading(角度)），或拿掉上一段的 passThrough() 並在中間加 .turn(角度)"
                            : "請在前面加一段 .turn(" + Math.round(Math.toDegrees(SwerveMath.angleWrapRad(wantedRad))) + ")"));
        }
    }

    // =====================================================================
    // 8. 內部類別
    // =====================================================================

    private enum HeadingMode { KEEP, POINTS, TANGENT, TANGENT_REVERSED, FACE_POINT }

    /** 使用者寫的一段 */
    private static final class Piece {
        String name;
        double[][] points;                               // 很密的點串，單位 m
        boolean isTurn = false;                          // true = 原地轉
        HeadingMode headingMode = HeadingMode.KEEP;
        double[][] headingPoints;                        // {走了幾成, 角度 deg}
        double[] facePoint;                              // 單位 m
        double speedMps = AutoConstants.kDefaultSegmentSpeedMps;
        boolean passThrough = false;
        double passSpeedMps = Double.POSITIVE_INFINITY;
        PathSegment.Action action;                       // 可為 null

        /** 走到這一段的 fraction（0 ~ 1）時，車頭要朝哪裡 (rad) */
        double headingAtRad(double fraction, double startRad, double x, double y, double tangentRad) {
            switch (headingMode) {
                case TANGENT:
                    return tangentRad;
                case TANGENT_REVERSED:
                    return tangentRad + Math.PI;
                case FACE_POINT:
                    return Math.atan2(facePoint[1] - y, facePoint[0] - x);
                case POINTS:
                    return interpolateHeadingRad(fraction, startRad);
                case KEEP:
                default:
                    return startRad;
            }
        }

        /** 在前後兩個指定角度之間，照走過的距離取比例（每一小段都轉最短的那一邊） */
        private double interpolateHeadingRad(double fraction, double startRad) {
            double fromFraction = 0.0, fromRad = startRad;
            for (double[] point : headingPoints) {
                double toRad = fromRad + SwerveMath.angleWrapRad(Math.toRadians(point[1]) - fromRad);
                if (fraction <= point[0]) {
                    double part = point[0] - fromFraction;
                    return part > 0.0 ? fromRad + (toRad - fromRad) * (fraction - fromFraction) / part : toRad;
                }
                fromFraction = point[0];
                fromRad = toRad;
            }
            return fromRad;
        }
    }
}
