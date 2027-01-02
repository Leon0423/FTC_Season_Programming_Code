package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.AimConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;

import java.util.ArrayList;
import java.util.List;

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
    private boolean parked = false;      // true = 車子停著：車速當作 0

    // 1-3 這一圈車子的狀態
    private final RobotState robot = new RobotState();
    private boolean hasSolution = false;
    private boolean hasHeading = false;
    private boolean hasDistance = false;

    // 1-4 每座砲台一份結果
    private final List<TurretAim> turrets = new ArrayList<>();
    private int pairSide = 0;            // 1 = 第一座瞄 y 較大的那一點，-1 = 較小的，0 = 還沒決定
    private boolean twoPoints = AimConstants.kPairTwoPoints;
    private double gapInches = AimConstants.kPairGapInches;
    private double flightSec = AimConstants.kBallFlightSec;   // 離 kBallFlightInches 時，球飛多久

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
    // 3. 設定：聯盟、左右修正
    // =====================================================================

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    /** true = 車子停著：不補償車速，射球的震動才不會讓目標跳來跳去 */
    public void setParked(boolean parked) {
        this.parked = parked;
    }

    /** 雙砲台：true = 雙點、false = 單點；gapInches = 雙點時兩點隔多遠 (in) */
    public void setPair(boolean twoPoints, double gapInches) {
        this.twoPoints = twoPoints;
        this.gapInches = gapInches;
    }

    /** 兩座的瞄準點現在隔多遠 (in)，單點是 0 */
    public double getPairGapInches() {
        return twoPoints ? gapInches : 0.0;
    }

    /** 邊跑邊射的補償：離 kBallFlightInches 時，球從出口飛到籃框要幾秒；0 = 不補償 */
    public void setFlightSec(double flightSec) {
        this.flightSec = flightSec;
    }

    public double getFlightSec() {
        return flightSec;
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
        half = pairSide = 0;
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
            stopTurretRates();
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
        if (parked) robot.vxInPerSec = robot.vyInPerSec = robot.omegaRadPerSec = 0.0;

        // 6-1 車子在哪個半場，就瞄那一半的籃框
        half = pickHalf(robot.xInches, half);
        double[] point = choosePoint();
        hasSolution = !Double.isNaN(point[0]) && !Double.isNaN(point[1]);
        if (!hasSolution) {
            stopTurretRates();
            return;
        }
        hasDistance = true;

        // 6-2 自訂的點不是籃框，不做角度修正
        if (isCustomPoint()) {
            for (TurretAim turret : turrets) {
                turret.solve(robot, point, flightSec);
                turret.seenDeg = 0.0;
            }
            return;
        }

        // 6-3 籃框：兩座砲台選「雙點」時，各瞄中心左右一點
        if (turrets.size() == 2) {
            solvePair(point);
        } else {
            for (TurretAim turret : turrets) turret.solve(robot, point, flightSec);
        }
        for (TurretAim turret : turrets) turret.seeFrom(robot, alliance, half);
    }

    private void solvePair(double[] goal) {
        TurretAim first = turrets.get(0), second = turrets.get(1);
        double gap = getPairGapInches();
        pairSide = pickSide(goal, robot.pivot(first.config), robot.pivot(second.config), pairSide, gap);
        double[][] points = splitGoal(goal, pairSide, gap);
        first.solve(robot, points[0], flightSec);
        second.solve(robot, points[1], flightSec);
    }

    private void stopTurretRates() {
        for (TurretAim turret : turrets) turret.rateRadPerSec = 0.0;
    }

    private boolean isCustomPoint() {
        return !Double.isNaN(customXInches) && !Double.isNaN(customYInches);
    }

    private double[] choosePoint() {
        return isCustomPoint() ? new double[]{customXInches, customYInches} : openingInHalf(alliance, half);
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

    /** 瞄哪一點 {x, y}（in）：開口的截面積中心，固定不隨車子位置變 */
    public static double[] openingInHalf(Alliance alliance, int half) {
        if (alliance == Alliance.BLUE) {
            return (half < 0 ? AimConstants.kBlueLeftGoalInches : AimConstants.kBlueRightGoalInches).clone();
        }
        // ! 轉 180° 之後左右也對調：紅方左半場的籃框，是從藍方右半場的轉過來的
        double[] blue = half < 0 ? AimConstants.kBlueRightGoalInches : AimConstants.kBlueLeftGoalInches;
        return new double[]{AimConstants.kFieldInches - blue[0], AimConstants.kFieldInches - blue[1]};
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

    /** 轉軸在 pivot 時，偏籃框正前方幾度 (deg)：站在車子面向籃框，偏左為正 */
    static double seenDeg(Alliance alliance, int half, double[] pivot) {
        return seenFromOpening(toOpening(alliance, half, pivot[0], pivot[1]))[0];
    }

    /** 從 (x, y) 看過去，開口左右兩邊的方向 {右, 左}（rad，相對瞄準點 aim 的方向）；太近或在開口裡面時是 null */
    private static double[] visibleEdgesRad(double[] opening, double[] aim, double xInches, double yInches) {
        double inward = opening[0] < AimConstants.kFieldInches / 2 ? 1.0 : -1.0;
        double dx = aim[0] - xInches, dy = aim[1] - yInches;
        double right = 0.0, left = 0.0;
        for (double[] corner : AimConstants.kOpeningInches) {
            double cx = opening[0] - xInches + inward * corner[0], cy = opening[1] - yInches + corner[1];
            double ahead = dx * cx + dy * cy;
            if (ahead <= 0.0) return null;
            double rad = Math.atan2(dx * cy - dy * cx, ahead);
            right = Math.min(right, rad);
            left = Math.max(left, rad);
        }
        return new double[]{right, left};
    }

    /** 瞄 aim 那一點時，砲台左右最多可以差幾度、整顆球還在開口裡面 (deg)：左右不一樣寬時取窄的那邊 */
    public static double openingToleranceDeg(double[] opening, double[] aim, double xInches, double yInches) {
        double[] edges = visibleEdgesRad(opening, aim, xInches, yInches);
        double distance = Math.hypot(aim[0] - xInches, aim[1] - yInches);
        if (edges == null || distance <= AimConstants.kBallInches) return 0.0;
        double openingRad = Math.min(-edges[0], edges[1]);
        double ballRad = Math.asin(AimConstants.kBallInches / 2 / distance);
        return Math.max(0.0, Math.toDegrees(openingRad - ballRad));
    }

    /** 車子現在這個位置的容許角度 (deg) */
    public double getOpeningToleranceDeg() {
        return getOpeningToleranceDeg(robot);
    }

    /** 車子在 at 時的容許角度 (deg)：從砲台轉軸算，兩座取窄的 */
    public double getOpeningToleranceDeg(RobotState at) {
        double[] opening = openingInHalf(alliance, pickHalf(at.xInches, half));
        double narrowestDeg = Double.POSITIVE_INFINITY, gap = turrets.size() == 2 ? getPairGapInches() : 0.0;
        // ! 雙點時兩座都偏離中心，比瞄中心窄大約三成
        double[][] aims = gap == 0.0 ? null : splitGoal(opening, pickSide(opening, at.pivot(turrets.get(0).config), at.pivot(turrets.get(1).config), pairSide, gap), gap);
        for (int i = 0; i < turrets.size(); i++) {
            double[] pivot = at.pivot(turrets.get(i).config);
            narrowestDeg = Math.min(narrowestDeg, openingToleranceDeg(opening, aims == null ? opening : aims[i], pivot[0], pivot[1]));
        }
        return narrowestDeg;
    }

    /** 差幾度以內可以送球 (deg)：平常 kReadyToleranceDeg，從側面或遠處看開口比它窄時照開口的 */
    public double getReadyToleranceDeg() {
        double readyDeg = TurretConstants.kReadyToleranceDeg;
        if (!hasSolution || isCustomPoint()) return readyDeg;
        // ! 不能比死區小：CR 型在死區裡就不動了，會永遠等不到
        double leastDeg = TurretConstants.kType == TurretConstants.Type.CR ? TurretConstants.kDeadbandDeg + 0.5 : 0.5;
        return SwerveMath.clamp(getOpeningToleranceDeg(), Math.min(leastDeg, readyDeg), readyDeg);
    }

    // =====================================================================
    // 8. 算式：雙砲台各瞄哪一點
    // =====================================================================

    /** 雙點：哪一座瞄哪一點；只有兩條瞄準線交叉了才對調，不會來回跳 */
    public static int pickSide(double[] goal, double[] a, double[] b, int side, double gapInches) {
        if (side == 0) side = 1;
        double[][] aim = splitGoal(goal, side, gapInches);
        return isCrossed(a, b, aim[0], aim[1]) ? -side : side;
    }

    /** true = 兩條瞄準線交叉 */
    public static boolean isCrossed(double[] a, double[] b, double[] aimA, double[] aimB) {
        return isLeftOf(a, aimA, b) != isLeftOf(a, aimA, aimB) && isLeftOf(b, aimB, a) != isLeftOf(b, aimB, aimA);
    }

    /** true = 從 from 往 to 看，point 在左邊 */
    private static boolean isLeftOf(double[] from, double[] to, double[] point) {
        return (to[0] - from[0]) * (point[1] - from[1]) - (to[1] - from[1]) * (point[0] - from[0]) > 0;
    }

    /** 雙砲台各自的瞄準點 {第一座 {x, y}, 第二座 {x, y}}（in）：截面積中心左右各拉開一半，固定不隨車子位置變 */
    public static double[][] splitGoal(double[] goal, int side, double gapInches) {
        double offset = side * gapInches / 2;
        return new double[][]{{goal[0], goal[1] + offset}, {goal[0], goal[1] - offset}};
    }

    // =====================================================================
    // 9. 內部類別：RobotState、TurretAim
    // =====================================================================

    /** 車子這一刻的位置與速度（場地座標；in、rad、in/s、rad/s） */
    public static final class RobotState {
        public double xInches, yInches, headingRad;
        public double vxInPerSec, vyInPerSec, omegaRadPerSec;

        public RobotState() {
        }

        /** 停在這個位置 */
        public RobotState(double xInches, double yInches, double headingRad) {
            this.xInches = xInches;
            this.yInches = yInches;
            this.headingRad = headingRad;
        }

        /** 這座砲台的轉軸在場地上的位置 {x, y}（in）：車子中心 + 安裝偏移，跟著車頭轉 */
        public double[] pivot(TurretConfig config) {
            return pivot(config.offsetXInches, config.offsetYInches);
        }

        public double[] pivot(double offsetXInches, double offsetYInches) {
            double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
            return new double[]{
                    xInches + offsetXInches * cos - offsetYInches * sin,
                    yInches + offsetXInches * sin + offsetYInches * cos};
        }

        /** 轉軸在場地上移動的速度 {x, y}（in/s）：車子平移 + 自轉甩出去的 */
        double[] pivotVelocity(double[] pivot) {
            return new double[]{
                    vxInPerSec - omegaRadPerSec * (pivot[1] - yInches),
                    vyInPerSec + omegaRadPerSec * (pivot[0] - xInches)};
        }

        /** 從轉軸瞄一點：{相對車頭要轉到幾 rad（-π ~ π）, 那個角度的變化速度 rad/s, 球要飛多遠 in} */
        public double[] aimFrom(double[] pivot, double[] point) {
            double dx = point[0] - pivot[0], dy = point[1] - pivot[1];
            double distance = Math.hypot(dx, dy);
            if (distance < AimConstants.kMinAimDistanceInches) return new double[]{Double.NaN, 0.0, distance};
            double[] velocity = pivotVelocity(pivot);
            double turretRad = SwerveMath.angleWrapRad(Math.atan2(dy, dx) - headingRad);
            double sightRate = (dy * velocity[0] - dx * velocity[1]) / (distance * distance);   // 視線在場地上轉多快
            return new double[]{turretRad, sightRate - omegaRadPerSec, distance};
        }
    }

    /** 一座砲台的瞄準結果 */
    public static final class TurretAim {
        final TurretConfig config;
        private double pointXInches = Double.NaN, pointYInches = Double.NaN;
        private double turretRad = 0.0, rateRadPerSec = 0.0, distanceInches = 0.0;
        private double driftXInches = 0.0, driftYInches = 0.0;
        private double seenDeg = 0.0;
        private double flightSec = 0.0;
        private double lastDriftX = 0.0, lastDriftY = 0.0, driftVx = 0.0, driftVy = 0.0;   // 補償量與它變化的速度 (in/s)
        private long lastNanos;
        private static final double kDriftFilterSec = 0.03;
        int table = 0;                           // 用哪一份「距離 → 轉速」換算飛行時間，Flywheel 會設

        private TurretAim(TurretConfig config) {
            this.config = config;
        }

        private void solve(RobotState robot, double[] point, double sampleSec) {
            pointXInches = point[0];
            pointYInches = point[1];
            double[] pivot = robot.pivot(config), ball = robot.pivotVelocity(pivot);
            // * 慢到 1 in/s 以下不補償，3 in/s 以上全補，中間慢慢加，目標才不會突然跳一下
            double weight = SwerveMath.clamp((Math.hypot(ball[0], ball[1]) - 1.0) / 2.0, 0.0, 1.0);
            double[] aim = robot.aimFrom(pivot, point);
            // 補償會改變距離，距離又會改變飛行時間：來回算 3 次就不會再變
            for (int i = 0; i < 3; i++) {
                flightSec = sampleSec * Flywheel.flightRatio(table, aim[2]);
                driftXInches = ball[0] * flightSec * weight;
                driftYInches = ball[1] * flightSec * weight;
                aim = robot.aimFrom(pivot, new double[]{point[0] - driftXInches, point[1] - driftYInches});
            }
            if (!Double.isNaN(aim[0])) turretRad = aim[0];
            rateRadPerSec = aim[1] + driftRate(point[0] - driftXInches - pivot[0], point[1] - driftYInches - pivot[1]);
            distanceInches = aim[2];
        }

        /**
         * 加速、煞車時補償量也在變，瞄準點跟著跑：讓砲台多轉多快 (rad/s) 才跟得上；{dx, dy} = 轉軸到瞄準點 (in)
         * ! 少了這個，全速換方向時砲台會落後最多 15°
         */
        private double driftRate(double dx, double dy) {
            long now = SwerveModule.nanoClock.getAsLong();
            double dtSec = (now - lastNanos) / 1e9;
            double distanceSquared = dx * dx + dy * dy;
            lastNanos = now;
            boolean fresh = dtSec > 0.0 && dtSec < 0.2;
            double keep = fresh ? Math.min(1.0, dtSec / kDriftFilterSec) : 0.0;
            driftVx = fresh ? driftVx + ((driftXInches - lastDriftX) / dtSec - driftVx) * keep : 0.0;
            driftVy = fresh ? driftVy + ((driftYInches - lastDriftY) / dtSec - driftVy) * keep : 0.0;
            lastDriftX = driftXInches;
            lastDriftY = driftYInches;
            return distanceSquared < 1.0 ? 0.0 : (dy * driftVx - dx * driftVy) / distanceSquared;
        }

        /** 邊跑邊射時用補償後的相對位置算，跟距離一致 */
        private void seeFrom(RobotState robot, Alliance alliance, int half) {
            double[] pivot = robot.pivot(config);
            seenDeg = AimTarget.seenDeg(alliance, half, new double[]{pivot[0] + driftXInches, pivot[1] + driftYInches});
        }

        public double getSeenDeg() {
            return seenDeg;
        }

        public double[] getPoint() {
            return new double[]{pointXInches, pointYInches};
        }

        public double[] getDrift() {
            return new double[]{driftXInches, driftYInches};
        }

        /** 這一球大約飛多久 (s) */
        public double getFlightSec() {
            return flightSec;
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
