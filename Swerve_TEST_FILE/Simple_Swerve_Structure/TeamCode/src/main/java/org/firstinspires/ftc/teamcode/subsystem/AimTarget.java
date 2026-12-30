package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.AimConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 瞄準計算：從車子的位置與速度，算出每座砲台要轉幾度（給 Turret）、離多遠（給 Flywheel）
 * ! 要比 Turret、Flywheel 先 RegisterBehavior
 */
public class AimTarget extends OpBehavior {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 車子的位置從哪裡來
    private final SwerveSubsystem swerve;
    private final Follower follower;
    private Alliance alliance;

    // 1-2 瞄哪裡（單位 in）
    private double customXInches = Double.NaN;
    private double customYInches = Double.NaN;
    private int half = 0;
    private static final double[] aimOffset = AimConstants.kAimOffsetInches.clone();   // 四個籃框共用
    private static AimConstants.AimMode aimMode = AimConstants.kAimMode;
    private static double[] aimPath = AimConstants.kAimPath.clone();
    private boolean testing = false;     // true = 實測中：就瞄設定的那一點

    // 1-3 這一圈車子的狀態
    private final RobotState robot = new RobotState();
    private boolean hasSolution = false;
    private boolean hasHeading = false;
    private boolean hasDistance = false;

    // 1-4 每座砲台一份結果
    private final List<TurretAim> turrets = new ArrayList<>();
    private int leftTurret = 0;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /** 手動、自寫自動用 */
    public AimTarget(SwerveSubsystem swerve, Alliance alliance) {
        this.swerve = swerve;
        this.follower = null;
        this.alliance = alliance;
    }

    /** Pedro 自動用 */
    public AimTarget(Follower follower, Alliance alliance) {
        this.swerve = null;
        this.follower = follower;
        this.alliance = alliance;
    }

    /** 多一座砲台：回傳它專屬的結果，之後每圈自動更新 */
    public TurretAim addTurret(TurretConfig config) {
        TurretAim turret = new TurretAim(config);
        turrets.add(turret);
        return turret;
    }

    // =====================================================================
    // 3. 設定：聯盟、瞄法、偏移量
    // =====================================================================

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public static void setAimMode(AimConstants.AimMode mode) {
        aimMode = mode;
    }

    public static AimConstants.AimMode getAimMode() {
        return aimMode;
    }

    /** 瞄準點離開口正中央多遠，四個籃框共用（單位 in） */
    public static double getAimOffset(int axis) {
        return aimOffset[axis];
    }

    public static void setAimOffset(int axis, double inches) {
        aimOffset[axis] = inches;
    }

    /** 現場微調：瞄準點往裡面（場地中央）、往左移（單位 in，面對開口看） */
    public static void nudge(double inInches, double leftInches) {
        aimOffset[0] += inInches;
        aimOffset[1] += leftInches;
    }

    /** 微調後的數字，可以直接抄回 AimConstants.kAimOffsetInches */
    public static String describeOffset() {
        return String.format(Locale.US, "{%.2f, %.2f}", aimOffset[0], aimOffset[1]);
    }

    public static void setAimPath(double[] path) {
        aimPath = path.clone();
    }

    public static double[] getAimPath() {
        return aimPath.clone();
    }

    /** 實測用：true = 就瞄「開口正中央 + 偏移量」那一點，不管瞄法與 kAimPath */
    public void setTesting(boolean testing) {
        this.testing = testing;
    }

    /** 改成瞄準場地上的一點（單位 in，不分聯盟） */
    public void aimAtPoint(double xInches, double yInches) {
        customXInches = xInches;
        customYInches = yInches;
    }

    /** 恢復瞄準籃框（預設） */
    public void aimAtGoal() {
        customXInches = customYInches = Double.NaN;
    }

    // =====================================================================
    // 4. 結果
    // =====================================================================

    /** true = 已經算出瞄準結果 */
    public boolean hasSolution() {
        return hasSolution;
    }

    /** true = 車頭方向可以相信 */
    boolean hasHeading() {
        return hasHeading;
    }

    /** true = 算出過距離 */
    public boolean hasDistance() {
        return hasDistance;
    }

    public int getHalf() {
        return half;
    }

    public RobotState getRobot() {
        return robot;
    }

    /** true = 已經用 RegisterBehavior 掛上 */
    boolean isRegistered() {
        return m_object != null;
    }

    // =====================================================================
    // 5. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        half = leftTurret = 0;
        hasSolution = hasHeading = hasDistance = false;
    }

    @Override
    public void Start() {
    }

    @Override
    public void Loop() {
        // ! 位置不能相信時不可沿用上一次的結果：車子還在動，會射到錯的方向
        if (!readRobot()) {
            hasSolution = false;
            for (TurretAim turret : turrets) turret.rateRadPerSec = 0.0;
            if (!hasHeading) robot.omegaRadPerSec = 0.0;
            return;
        }
        solve();
    }

    @Override
    public void Stop() {
        hasSolution = hasHeading = hasDistance = false;
    }

    // =====================================================================
    // 6. 每圈的計算
    // =====================================================================

    /** 讀車子的位置與速度 */
    private boolean readRobot() {
        if (swerve != null) {
            hasHeading = swerve.isHeadingReadable() && !swerve.isHeadingBroken();
            SwerveMath.Pose2d pose = swerve.getPose();
            if (hasHeading) {
                robot.headingRad = pose.getHeading();
                robot.omegaRadPerSec = swerve.getVelOmegaRadPerSec();
            }
            if (swerve.isPoseLost() || swerve.isPoseBroken()) return false;
            robot.xInches = DistanceUnit.METER.toInches(pose.getX());
            robot.yInches = DistanceUnit.METER.toInches(pose.getY());
            robot.vxInPerSec = DistanceUnit.METER.toInches(swerve.getVelXMps());
            robot.vyInPerSec = DistanceUnit.METER.toInches(swerve.getVelYMps());
            return true;
        }
        hasHeading = !(follower.localizer instanceof PedroConstants.SafePinpoint
                && ((PedroConstants.SafePinpoint) follower.localizer).isLost());
        if (!hasHeading) return false;
        Pose pose = follower.pose();
        Velocity velocity = follower.velocity();
        robot.xInches = pose.x();
        robot.yInches = pose.y();
        robot.headingRad = pose.heading();
        robot.vxInPerSec = velocity.vx;
        robot.vyInPerSec = velocity.vy;
        robot.omegaRadPerSec = velocity.omega;
        return true;
    }

    private void solve() {
        // 6-1 車子在哪個半場，就瞄那一半的籃框
        half = pickHalf(robot.xInches, half);
        double[] point = choosePoint();
        hasSolution = !Double.isNaN(point[0]) && !Double.isNaN(point[1]);
        if (!hasSolution) {
            for (TurretAim turret : turrets) turret.rateRadPerSec = 0.0;
            return;
        }
        hasDistance = true;

        // 6-2 兩座砲台：從同一點往左右各拉開一半，兩條線才不會交叉
        if (turrets.size() == 2 && !testing && Double.isNaN(customXInches)) {
            double[] a = robot.pivot(turrets.get(0).config), b = robot.pivot(turrets.get(1).config);
            leftTurret = pickLeft(point, a, b, leftTurret, AimConstants.kPairGapInches);
            double[] pair = splitGoal(point, a, b, leftTurret, AimConstants.kPairGapInches);
            turrets.get(0).solve(robot, movedTo(point, pair[0], pair[1]));
            turrets.get(1).solve(robot, movedTo(point, pair[2], pair[3]));
            return;
        }

        // 6-3 一座：直接瞄那一點
        for (TurretAim turret : turrets) turret.solve(robot, point);
    }

    private double[] choosePoint() {
        if (!Double.isNaN(customXInches) && !Double.isNaN(customYInches)) return new double[]{customXInches, customYInches, 0.0, 0.0};
        double[] goal = goalInHalf(alliance, half, aimOffset);
        if (testing) return new double[]{goal[0], goal[1], 0.0, 0.0};
        // ! 兩座砲台已經左右拉開，再移到三分之一會太靠近邊
        if (aimMode == AimConstants.AimMode.PROJECTION && turrets.size() == 2) return projectionPoint(goal, 0.0, 0.0);
        if (aimMode == AimConstants.AimMode.POINT || aimMode == AimConstants.AimMode.LINE && turrets.size() == 2) {
            return pathAim(alliance, half, goal, aimPath, robot.xInches, robot.yInches, robot.vxInPerSec, robot.vyInPerSec);
        }
        return aimPoint(aimMode, goal, robot.xInches, robot.yInches, robot.vxInPerSec, robot.vyInPerSec);
    }

    // =====================================================================
    // 7. 算式：籃框在哪、瞄哪一點
    // =====================================================================

    /** 車子在哪個半場 */
    public static int pickHalf(double robotXInches, int half) {
        double pastInches = robotXInches - AimConstants.kFieldInches / 2;
        if (half != 0 && Math.abs(pastInches) <= AimConstants.kHalfSwitchInches) return half;
        return pastInches < 0 ? -1 : 1;
    }

    /** 開口正中央在場地上的位置 {x, y}（in） */
    public static double[] openingInHalf(Alliance alliance, int half) {
        if (alliance == Alliance.BLUE) return (half < 0 ? AimConstants.kBlueLeftGoalInches : AimConstants.kBlueRightGoalInches).clone();
        // ! 轉 180° 之後左右也對調：紅方左半場的籃框，是從藍方右半場的轉過來的
        double[] blue = half < 0 ? AimConstants.kBlueRightGoalInches : AimConstants.kBlueLeftGoalInches;
        return new double[]{AimConstants.kFieldInches - blue[0], AimConstants.kFieldInches - blue[1]};
    }

    /** 這個籃框的瞄準點 {x, y}（in）= 開口正中央 + 偏移量 */
    public static double[] goalInHalf(Alliance alliance, int half, double[] offset) {
        double[] middle = openingInHalf(alliance, half);
        double sign = inwardSign(half);
        return new double[]{middle[0] + sign * offset[0], middle[1] + sign * offset[1]};
    }

    /** 場地座標 → 從這個籃框的開口正中央看 {往場地中央, 往左}（in） */
    public static double[] toOpening(Alliance alliance, int half, double xInches, double yInches) {
        double[] middle = openingInHalf(alliance, half);
        double sign = inwardSign(half);
        return new double[]{sign * (xInches - middle[0]), sign * (yInches - middle[1])};
    }

    /** 左半場的開口：往場地中央 = +x、往左 = +y */
    private static double inwardSign(int half) {
        return half < 0 ? 1.0 : -1.0;
    }

    /** 車子在開口的哪裡 {方向 (deg，正前方 0、往左為正), 離開口正中央多遠 (in)} */
    static double[] seenFromOpening(double[] opening) {
        return new double[]{Math.toDegrees(Math.atan2(opening[1], -opening[0])), Math.hypot(opening[0], opening[1])};
    }

    /** 瞄準點沿著 path移到哪裡 {x, y, 移動的速度 x, y}（in、in/s） */
    public static double[] pathAim(Alliance alliance, int half, double[] goal, double[] path,
                            double robotXInches, double robotYInches, double robotVxInPerSec, double robotVyInPerSec) {
        double[] at = toOpening(alliance, half, robotXInches, robotYInches), seen = seenFromOpening(at);
        double sign = half < 0 ? 1.0 : -1.0, far = Math.max(seen[1], AimConstants.kMinAimDistanceInches);
        double in = sign * robotVxInPerSec, left = sign * robotVyInPerSec;
        double rate = (path[0] == 0.0 ? Math.toDegrees(at[1] * in - at[0] * left) / (far * far) : (at[0] * in + at[1] * left) / far) / path[2];
        double t = (seen[(int) path[0]] - path[1]) / path[2];
        if (Math.abs(t) > 1.0) {
            t = Math.signum(t);
            rate = 0.0;
        }
        return new double[]{goal[0] + sign * t * (path[3] + path[4] * t), goal[1] + sign * t * (path[5] + path[6] * t),
                sign * rate * (path[3] + 2.0 * path[4] * t), sign * rate * (path[5] + 2.0 * path[6] * t)};
    }

    /**
     * 底邊中點沿著底邊移 slide {x, y, 移動的速度 x, y, 從底邊到開口中間 x, y}（單位 in、in/s）
     * 平行投影不改變比例：正射影的中點、三分之一，就是底邊的中點、三分之一
     */
    public static double[] projectionPoint(double[] goal, double slideInches, double slideInPerSec) {
        double inward = goal[0] < AimConstants.kFieldInches / 2 ? 1.0 : -1.0;
        double[] right = AimConstants.kOpeningInches[0], left = AimConstants.kOpeningInches[4];
        double toX = inward * (left[0] + right[0]) / 2, toY = inward * (left[1] + right[1]) / 2;
        return new double[]{goal[0] + toX, goal[1] + toY + slideInches, 0.0, slideInPerSec, -toX, -toY};
    }

    /** 正射影要從中點往場地 +y 移多少 (in)：正面 0、在旁邊往遠側移到三分之一、太斜時回到 0 */
    private static double projectionSlide(double[] goal, double robotXInches, double robotYInches) {
        double halfEdge = AimConstants.kOpeningInches[4][1], third = halfEdge / 3, side = goal[1] - robotYInches;
        double beside = SwerveMath.clamp((Math.abs(side) - halfEdge) / AimConstants.kThirdSlideInches, 0.0, 1.0);
        // 三分之一那點離端點，從車子看過去有幾顆球寬：0.5 顆以下瞄正中間，0.6 顆以上瞄三分之一
        double toEdgeX = projectionPoint(goal, 0.0, 0.0)[0] - robotXInches;
        double seenBalls = (halfEdge - third) * Math.abs(toEdgeX) / Math.max(1e-6, Math.hypot(toEdgeX, side)) / AimConstants.kBallInches;
        return Math.copySign(third * beside * SwerveMath.clamp((seenBalls - 0.5) / 0.1, 0.0, 1.0), side);
    }

    /** 同一種瞄準點換到別的位置，其他欄位不變 */
    public static double[] movedTo(double[] point, double xInches, double yInches) {
        double[] moved = point.clone();
        moved[0] = xInches;
        moved[1] = yInches;
        return moved;
    }

    /** 瞄哪一點 {x, y, 那一點沿著 x、y 移動的速度}（單位 in、in/s）；PROJECTION 多兩格，見 projectionPoint() */
    public static double[] aimPoint(AimConstants.AimMode mode, double[] goal, double robotXInches, double robotYInches,
                                    double robotVxInPerSec, double robotVyInPerSec) {
        if (mode == AimConstants.AimMode.PROJECTION) {
            double dtSec = 0.001, now = projectionSlide(goal, robotXInches, robotYInches);
            double next = projectionSlide(goal, robotXInches + robotVxInPerSec * dtSec, robotYInches + robotVyInPerSec * dtSec);
            return projectionPoint(goal, now, (next - now) / dtSec);
        }
        if (mode == AimConstants.AimMode.CHORD) {
            double dtSec = 0.01;
            double[] now = chordPoint(goal, new double[]{robotXInches, robotYInches});
            double[] next = chordPoint(goal, new double[]{robotXInches + robotVxInPerSec * dtSec, robotYInches + robotVyInPerSec * dtSec});
            return new double[]{now[0], now[1], (next[0] - now[0]) / dtSec, (next[1] - now[1]) / dtSec};
        }
        if (mode == AimConstants.AimMode.POINT) return new double[]{goal[0], goal[1], 0.0, 0.0};
        double perInch = AimConstants.kLineHalfInches / AimConstants.kLineFullInches;
        double slide = (goal[1] - robotYInches) * perInch;
        if (Math.abs(slide) >= AimConstants.kLineHalfInches) {
            return new double[]{goal[0], goal[1] + Math.copySign(AimConstants.kLineHalfInches, slide), 0.0, 0.0};
        }
        return new double[]{goal[0], goal[1] + slide, 0.0, -robotVyInPerSec * perInch};
    }

    /** 最長線的中點與兩端 {中點 x, y, 近端 x, y, 遠端 x, y}（單位 in） */
    public static double[] chordPoint(double[] goal, double[] from) {
        double inward = goal[0] < AimConstants.kFieldInches / 2 ? 1.0 : -1.0;
        double[][] corners = AimConstants.kOpeningInches;
        double px = (from[0] - goal[0]) * inward, py = from[1] - goal[1];
        if (px > corners[0][0] - AimConstants.kMinAimDistanceInches) {
            return new double[]{goal[0], goal[1], goal[0], goal[1], goal[0], goal[1]};
        }
        double[] line = new double[6];
        double longest = 0.0;
        for (double[] through : corners) {
            double dx = through[0] - px, dy = through[1] - py, length = Math.hypot(dx, dy);
            dx /= length;
            dy /= length;
            double near = Double.POSITIVE_INFINITY, far = Double.NEGATIVE_INFINITY;
            for (int i = 0; i < corners.length; i++) {
                double[] a = corners[i], b = corners[(i + 1) % corners.length];
                double ex = b[0] - a[0], ey = b[1] - a[1], turn = dx * ey - dy * ex;
                if (Math.abs(turn) < 1e-9) continue;   // 跟這一邊平行
                double along = ((a[0] - px) * dy - (a[1] - py) * dx) / turn;   // 0 ~ 1 = 碰在這一邊上
                if (along < -1e-9 || along > 1 + 1e-9) continue;
                double reach = ((a[0] - px) * ey - (a[1] - py) * ex) / turn;
                near = Math.min(near, reach);
                far = Math.max(far, reach);
            }
            if (far - near <= longest + 1e-9) continue;
            longest = far - near;
            double[] reaches = {(near + far) / 2, near, far};
            for (int i = 0; i < reaches.length; i++) {
                line[2 * i] = goal[0] + (px + dx * reaches[i]) * inward;
                line[2 * i + 1] = goal[1] + py + dy * reaches[i];
            }
        }
        return line;
    }

    // =====================================================================
    // 8. 算式：雙砲台分左右
    // =====================================================================

    /** 雙砲台：從車子往目標看，哪一座在左邊 */
    public static int pickLeft(double[] goal, double[] a, double[] b, int left, double gapInches) {
        double dx = goal[0] - (a[0] + b[0]) / 2, dy = goal[1] - (a[1] + b[1]) / 2;
        double aLeftInches = ((a[1] - b[1]) * dx - (a[0] - b[0]) * dy) / Math.max(1e-6, Math.hypot(dx, dy));
        if (left != 0 && Math.abs(aLeftInches) <= AimConstants.kPairSwitchInches
                && !isCrossed(a, b, splitGoal(goal, a, b, left, gapInches))) return left;
        return aLeftInches >= 0 ? 1 : -1;
    }

    /** true = 兩條瞄準線交叉 */
    private static boolean isCrossed(double[] a, double[] b, double[] aim) {
        double[] aimA = {aim[0], aim[1]}, aimB = {aim[2], aim[3]};
        return isLeftOf(a, aimA, b) != isLeftOf(a, aimA, aimB) && isLeftOf(b, aimB, a) != isLeftOf(b, aimB, aimA);
    }

    /** true = 從 from 往 to 看，point 在左邊 */
    private static boolean isLeftOf(double[] from, double[] to, double[] point) {
        return (to[0] - from[0]) * (point[1] - from[1]) - (to[1] - from[1]) * (point[0] - from[0]) > 0;
    }

    /**
     * 雙砲台各自的瞄準點 {a 的 x, a 的 y, b 的 x, b 的 y, 兩條瞄準線在目標處隔多遠}（單位 in）
     * ! 隔的距離小於 kBallInches 時球可能相撞，不要兩座同時射
     * ! 這是在目標處的距離：一座在另一座正後面時，剛射出去那一段俯視是疊在一起的，移瞄準點分不開，要把車頭轉開
     */
    public static double[] splitGoal(double[] goal, double[] a, double[] b, int left, double gapInches) {
        double dx = goal[0] - (a[0] + b[0]) / 2, dy = goal[1] - (a[1] + b[1]) / 2;
        double distance = Math.hypot(dx, dy);
        double across = distance < AimConstants.kMinAimDistanceInches ? 1.0 : dx / distance;   // 線上 1 in 看起來有多寬
        double offset = Math.min(AimConstants.kLineHalfInches, gapInches / 2 / Math.abs(across));
        double aOffset = across < 0 ? -left * offset : left * offset;
        return new double[]{goal[0], goal[1] + aOffset, goal[0], goal[1] - aOffset, 2 * offset * Math.abs(across)};
    }

    // =====================================================================
    // 9. 內部類別：RobotState、TurretAim
    // =====================================================================

    /** 車子這一刻的位置與速度（場地座標；in、rad、in/s、rad/s） */
    public static final class RobotState {
        public double xInches, yInches, headingRad;
        public double vxInPerSec, vyInPerSec, omegaRadPerSec;

        /** 這座砲台的轉軸在場地上的位置 {x, y}（in）：車子中心 + 安裝偏移，跟著車頭轉 */
        public double[] pivot(TurretConfig config) {
            return pivot(config.offsetXInches, config.offsetYInches);
        }

        public double[] pivot(double offsetXInches, double offsetYInches) {
            double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
            return new double[]{xInches + offsetXInches * cos - offsetYInches * sin, yInches + offsetXInches * sin + offsetYInches * cos};
        }

        /** 轉軸在場地上移動的速度 {x, y}（in/s）：車子平移 + 自轉甩出去的 */
        double[] pivotVelocity(double[] pivot) {
            return new double[]{vxInPerSec - omegaRadPerSec * (pivot[1] - yInches), vyInPerSec + omegaRadPerSec * (pivot[0] - xInches)};
        }

        /** 從轉軸瞄一點：{相對車頭要轉到幾 rad（-π ~ π）, 那個角度的變化速度 rad/s, 球要飛多遠 in} */
        public double[] aimFrom(double[] pivot, double[] point) {
            double dx = point[0] - pivot[0], dy = point[1] - pivot[1], distance = Math.hypot(dx, dy);
            if (distance < AimConstants.kMinAimDistanceInches) return new double[]{Double.NaN, 0.0, distance};
            double[] velocity = pivotVelocity(pivot);
            double vx = velocity[0] - point[2], vy = velocity[1] - point[3];
            // ! 球要落在開口中間，不是底邊上：距離要多算這一段，不然會射太短
            double flyInches = point.length > 4 ? Math.hypot(dx + point[4], dy + point[5]) : distance;
            return new double[]{SwerveMath.angleWrapRad(Math.atan2(dy, dx) - headingRad),
                    (dy * vx - dx * vy) / (distance * distance) - omegaRadPerSec, flyInches};
        }
    }

    /** 一座砲台的瞄準結果 */
    public static final class TurretAim {
        final TurretConfig config;
        private double pointXInches = Double.NaN, pointYInches = Double.NaN;
        private double turretRad = 0.0, rateRadPerSec = 0.0, distanceInches = 0.0;
        private double driftXInches = 0.0, driftYInches = 0.0;

        private TurretAim(TurretConfig config) {
            this.config = config;
        }

        private void solve(RobotState robot, double[] point) {
            pointXInches = point[0];
            pointYInches = point[1];
            double[] pivot = robot.pivot(config), ball = robot.pivotVelocity(pivot);
            double leadSec = Math.hypot(ball[0], ball[1]) > 2.0 ? AimConstants.kBallFlightSec : 0.0;
            driftXInches = ball[0] * leadSec;
            driftYInches = ball[1] * leadSec;
            double[] aim = robot.aimFrom(pivot, movedTo(point, point[0] - driftXInches, point[1] - driftYInches));
            if (!Double.isNaN(aim[0])) turretRad = aim[0];
            rateRadPerSec = aim[1];
            distanceInches = aim[2];
        }

        public double[] getPoint() {
            return new double[]{pointXInches, pointYInches};
        }

        public double[] getDrift() {
            return new double[]{driftXInches, driftYInches};
        }

        /** 砲台要轉到的角度 (rad，-π ~ π，相對車頭) */
        public double getTurretRad() {
            return turretRad;
        }

        /** 上面那個角度正在變化的速度 (rad/s) */
        public double getRateRadPerSec() {
            return rateRadPerSec;
        }

        /** 這座射出去的球要飛多遠 (in)，給飛輪查轉速 */
        public double getDistanceInches() {
            return distanceInches;
        }
    }
}
