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

    // 1-2 自己指定的目標（單位 in）；NaN = 用 AimConstants 的目標
    private double customXInches = Double.NaN;
    private double customYInches = Double.NaN;
    private double side = 1.0;           // 目標在哪個半場：+1 = y 正，-1 = y 負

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

    /** 恢復瞄準 AimConstants 的目標（預設） */
    public void aimAtGoal() {
        customXInches = customYInches = Double.NaN;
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
        // 6-1 目標座標：紅方 x 變號，y 跟著車子所在的半場
        if (Math.abs(robotYInches) > AimConstants.kSideSwitchInches) side = Math.signum(robotYInches);
        double targetX = customXInches, targetY = customYInches;
        if (Double.isNaN(targetX) || Double.isNaN(targetY)) {
            targetX = AimConstants.kBlueTargetXInches * (alliance == Alliance.RED ? -1.0 : 1.0);
            targetY = AimConstants.kBlueTargetYInches * side;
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
