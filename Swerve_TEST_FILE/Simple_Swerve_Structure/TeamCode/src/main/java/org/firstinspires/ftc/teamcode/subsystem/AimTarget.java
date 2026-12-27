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
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;

import java.util.Locale;

/**
 * 瞄準計算：從車子的位置與速度，算出目標的距離（給 Flywheel）與砲台角度（給 Turret）
 *
 * 不碰任何硬體，車子的位置從建構子傳進來的底盤讀：
 *   手動、自寫自動  new AimTarget(swerve, 聯盟)
 *   Pedro 自動      new AimTarget(follower, 聯盟)
 *
 * * 每圈先跑 OpMode.Loop()（底盤讀位置），再跑這裡，所以用的是這一圈的位置，不會慢一圈
 * ! 要比 Turret、Flywheel 先 RegisterBehavior
 *
 * 單位：距離 in、角度 rad（逆時針為正）
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 選擇目標
 *   4. 結果
 *   5. 生命週期
 *   6. 內部計算
 */
public class AimTarget extends OpBehavior {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 車子的位置從哪裡來（兩個只會有一個不是 null）
    private final SwerveSubsystem swerve;
    private final Follower follower;
    private Alliance alliance;

    // 1-2 自己指定的目標（單位 in）；NaN = 用下面的 blueLeftGoal / blueRightGoal
    private double customXInches = Double.NaN;
    private double customYInches = Double.NaN;
    private int half = 0;                // 車子在哪個半場：-1 = x < 72，+1 = x > 72，0 = 還不知道
    // * static：現場用手把微調過的瞄準點，重按 INIT 還在；重開 App 才回到 AimConstants 的值
    private static final double[] blueLeftGoal = AimConstants.kBlueLeftGoalInches.clone();
    private static final double[] blueRightGoal = AimConstants.kBlueRightGoalInches.clone();

    // 1-3 這一圈車子的狀態（場地座標）
    private double robotXInches, robotYInches, robotHeadingRad;
    private double robotVxInPerSec, robotVyInPerSec, robotOmegaRadPerSec;

    // 1-4 結果
    private boolean hasSolution = false;
    private boolean hasHeading = false;
    private boolean hasDistance = false;
    private double distanceInches = 0.0;
    private double turretRad = 0.0;
    private double turretRateRadPerSec = 0.0;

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

    // =====================================================================
    // 3. 選擇目標
    // =====================================================================

    /** 換聯盟（手動在 INIT 按 X / B 選，所以建構之後還會變） */
    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    /** 改成瞄準場地上的一點（單位 in，不分聯盟）；砲台與飛輪距離都會跟著換 */
    public void aimAtPoint(double xInches, double yInches) {
        customXInches = xInches;
        customYInches = yInches;
    }

    /** 恢復瞄準 CELL（預設）：AimConstants 的值，加上現場微調過的量 */
    public void aimAtGoal() {
        customXInches = customYInches = Double.NaN;
    }

    /** 車子在哪個半場（-1 = 左、+1 = 右）；half = 上一圈的結果，0 = 還不知道。模擬器也用這一個 */
    public static int pickHalf(double robotXInches, int half) {
        double pastInches = robotXInches - AimConstants.kFieldInches / 2;
        if (half != 0 && Math.abs(pastInches) <= AimConstants.kHalfSwitchInches) return half;
        return pastInches < 0 ? -1 : 1;
    }

    /** 這個聯盟在這個半場的瞄準點 {x, y}；給的是藍方的左、右兩點，紅方 = 整個場地轉 180° */
    public static double[] goalInHalf(Alliance alliance, int half, double[] blueLeft, double[] blueRight) {
        if (alliance == Alliance.BLUE) return half < 0 ? blueLeft : blueRight;
        // ! 轉 180° 之後左右也對調：紅方左半場的點，是從藍方右半場的點轉過來的
        double[] blue = half < 0 ? blueRight : blueLeft;
        return new double[]{AimConstants.kFieldInches - blue[0], AimConstants.kFieldInches - blue[1]};
    }

    /** 現場微調：把現在瞄的那個 CELL 的瞄準點往遠處、往左移（單位 in，面對開口看）；兩個 CELL 分開記 */
    public void nudge(double farInches, double leftInches) {
        if (half != 0) nudgeGoal(alliance, half, blueLeftGoal, blueRightGoal, farInches, leftInches);
    }

    /** nudge() 的計算：直接改藍方那一點。遠 = 往場地中央，跟車頭、聯盟都無關 */
    public static void nudgeGoal(Alliance alliance, int half, double[] blueLeft, double[] blueRight,
                                 double farInches, double leftInches) {
        boolean isLeftGoal = (alliance == Alliance.BLUE) == (half < 0);
        double[] goal = isLeftGoal ? blueLeft : blueRight;
        double sign = isLeftGoal ? 1.0 : -1.0;   // 右邊的 CELL 開口朝另一面，遠與左都相反
        goal[0] += sign * farInches;
        goal[1] += sign * leftInches;
    }

    /** 微調後的數字，可以直接抄回 AimConstants */
    public static String describeGoals() {
        return String.format(Locale.US, "左 {%.1f, %.1f}  右 {%.1f, %.1f}",
                blueLeftGoal[0], blueLeftGoal[1], blueRightGoal[0], blueRightGoal[1]);
    }

    /**
     * 雙砲台：從車子往目標看，哪一座在左邊（+1 = a、-1 = b）；left = 上一圈的結果，0 = 還不知道
     * a、b = 兩座轉軸在場地上的位置 {x, y}（單位 in）
     *
     * * 兩座幾乎前後排成一直線時，左右會因為車子小晃動一直變：先維持原本的分法，直到兩條瞄準線真的要交叉
     */
    public static int pickLeft(double[] goal, double[] a, double[] b, int left, double gapInches) {
        double dx = goal[0] - (a[0] + b[0]) / 2, dy = goal[1] - (a[1] + b[1]) / 2;
        double aLeftInches = ((a[1] - b[1]) * dx - (a[0] - b[0]) * dy) / Math.max(1e-6, Math.hypot(dx, dy));
        if (left != 0 && Math.abs(aLeftInches) <= AimConstants.kPairSwitchInches
                && !isCrossed(a, b, splitGoal(goal, a, b, left, gapInches))) return left;
        return aLeftInches >= 0 ? 1 : -1;
    }

    /** true = 兩條瞄準線交叉；aim = splitGoal() 的結果 */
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
     *
     * * 左邊那座瞄左、右邊那座瞄右，兩條線各在一側，所以不會交叉
     * * 從側面射時開口看起來變窄，要沿著線拉得更開才隔得一樣遠；拉到線的兩端還不夠時，隔的距離會變小
     * ! 隔的距離小於 kBallInches 時球可能相撞，不要兩座同時射
     * ! 這是在目標處的距離：一座在另一座正後面時，剛射出去那一段俯視是疊在一起的，移瞄準點分不開，要把車頭轉開
     * 目前車上只有一座砲台，只有模擬器用到；裝了第二座再接進 Loop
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
    // 4. 結果
    // =====================================================================

    /** true = 已經算出瞄準結果；目標座標還沒填，或位置不能相信（Pinpoint 斷線）時是 false */
    public boolean hasSolution() {
        return hasSolution;
    }

    /** true = 車頭方向可以相信（里程輪線掉了也還是 true） */
    boolean hasHeading() {
        return hasHeading;
    }

    /** true = 算出過距離；斷線時沿用最後一次的，飛輪才不會射到一半停下來 */
    public boolean hasDistance() {
        return hasDistance;
    }

    /** 砲台轉軸到目標的距離 (in) */
    public double getDistanceInches() {
        return distanceInches;
    }

    /** 砲台要轉到的角度 (rad，-π ~ π，相對車頭) */
    public double getTurretRad() {
        return turretRad;
    }

    /** 上面那個角度正在變化的速度 (rad/s) */
    public double getTurretRateRadPerSec() {
        return turretRateRadPerSec;
    }

    /** 車頭方向 (rad，場地座標) */
    public double getRobotHeadingRad() {
        return robotHeadingRad;
    }

    /** 車子自轉速度 (rad/s) */
    public double getRobotOmegaRadPerSec() {
        return robotOmegaRadPerSec;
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
        half = 0;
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
            turretRateRadPerSec = 0.0;
            if (!hasHeading) robotOmegaRadPerSec = 0.0;
            return;
        }
        solve();
    }

    @Override
    public void Stop() {
        hasSolution = hasHeading = hasDistance = false;
    }

    // =====================================================================
    // 6. 內部計算
    // =====================================================================

    /** 讀車子的位置與速度；m → in 只在這裡換算。回傳 false = 讀不到位置 */
    private boolean readRobot() {
        if (swerve != null) {
            // * 斷線過就算接回來位置也不準，等駕駛重設（A 鍵）才恢復瞄準
            // * 車頭方向分開看：只掉里程輪線時朝向仍然是對的，砲台還可以指向場地方向
            hasHeading = swerve.isHeadingReadable() && !swerve.isHeadingBroken();
            SwerveMath.Pose2d pose = swerve.getPose();
            if (hasHeading) {
                robotHeadingRad = pose.getHeading();
                robotOmegaRadPerSec = swerve.getVelOmegaRadPerSec();
            }
            if (swerve.isPoseLost() || swerve.isPoseBroken()) return false;
            robotXInches = DistanceUnit.METER.toInches(pose.getX());
            robotYInches = DistanceUnit.METER.toInches(pose.getY());
            robotVxInPerSec = DistanceUnit.METER.toInches(swerve.getVelXMps());
            robotVyInPerSec = DistanceUnit.METER.toInches(swerve.getVelYMps());
            return true;
        }
        hasHeading = !(follower.localizer instanceof PedroConstants.SafePinpoint
                && ((PedroConstants.SafePinpoint) follower.localizer).isLost());
        if (!hasHeading) return false;
        Pose pose = follower.pose();
        Velocity velocity = follower.velocity();
        robotXInches = pose.x();
        robotYInches = pose.y();
        robotHeadingRad = pose.heading();
        robotVxInPerSec = velocity.vx;
        robotVyInPerSec = velocity.vy;
        robotOmegaRadPerSec = velocity.omega;
        return true;
    }

    private void solve() {
        // 6-1 目標座標：車子在哪個半場，就瞄準那一半的點
        half = pickHalf(robotXInches, half);
        double targetX = customXInches, targetY = customYInches;
        if (Double.isNaN(targetX) || Double.isNaN(targetY)) {
            double[] goal = goalInHalf(alliance, half, blueLeftGoal, blueRightGoal);
            targetX = goal[0];
            targetY = goal[1];
        }
        hasSolution = !Double.isNaN(targetX) && !Double.isNaN(targetY);
        if (!hasSolution) {
            turretRateRadPerSec = 0.0;
            return;
        }

        // 6-2 砲台轉軸的位置：車子中心 + 安裝偏移（轉成場地座標）
        double cos = Math.cos(robotHeadingRad), sin = Math.sin(robotHeadingRad);
        double offsetX = TurretConstants.kOffsetXInches * cos - TurretConstants.kOffsetYInches * sin;
        double offsetY = TurretConstants.kOffsetXInches * sin + TurretConstants.kOffsetYInches * cos;

        // 6-3 轉軸 → 目標的距離與角度
        double dx = targetX - robotXInches - offsetX;
        double dy = targetY - robotYInches - offsetY;
        distanceInches = Math.hypot(dx, dy);
        hasDistance = true;
        if (distanceInches < AimConstants.kMinAimDistanceInches) {
            turretRateRadPerSec = 0.0;
            return;
        }
        turretRad = SwerveMath.angleWrapRad(Math.atan2(dy, dx) - robotHeadingRad);

        // 6-4 角度變化速度 = 目標方位的變化 − 車子自轉
        double pivotVx = robotVxInPerSec - robotOmegaRadPerSec * offsetY;
        double pivotVy = robotVyInPerSec + robotOmegaRadPerSec * offsetX;
        turretRateRadPerSec = (dy * pivotVx - dx * pivotVy) / (distanceInches * distanceInches) - robotOmegaRadPerSec;
    }
}
