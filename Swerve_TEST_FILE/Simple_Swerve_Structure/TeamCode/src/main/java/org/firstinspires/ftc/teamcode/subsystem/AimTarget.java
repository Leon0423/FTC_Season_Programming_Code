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
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;

/**
 * 瞄準計算：從車子的位置與速度，算出目標的距離（給 Flywheel）與砲台角度（給 Turret）
 *
 * 這裡只管「機器中心在哪、目標在哪」；每座砲台用自己的 offset 呼叫 solve()，單砲台、雙砲台都一樣
 *
 * 不碰任何硬體，車子的位置從建構子傳進來的底盤讀：
 *   手動、自寫自動  new AimTarget(swerve, 聯盟)
 *   Pedro 自動      new AimTarget(follower, 聯盟)
 *
 * * 每圈先跑 OpMode.Loop()（底盤讀位置），再跑這裡，所以用的是這一圈的位置，不會慢一圈
 * ! 要比 Turret、Flywheel 先 RegisterBehavior
 *
 * 單位：距離 in、角度 rad（逆時針為正）；座標跟模擬器一樣，原點在場地角落，見 AimConstants 4-1
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 選擇目標
 *   4. 結果
 *   5. 生命週期
 *   6. 內部計算
 *   7. 內部類別 Solution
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
    private double targetXInches, targetYInches;   // 這一圈真正瞄準的點

    // 1-3 這一圈車子的狀態（場地座標）
    private double robotXInches, robotYInches, robotHeadingRad;
    private double robotVxInPerSec, robotVyInPerSec, robotOmegaRadPerSec;

    // 1-4 結果
    private boolean hasSolution = false;
    private boolean hasHeading = false;
    private boolean hasDistance = false;
    private double distanceInches = 0.0;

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

    /** 砲台轉軸到目標的距離 (in)；雙砲台時是兩座轉軸的中間到目標 */
    public double getDistanceInches() {
        return distanceInches;
    }

    /**
     * 算出一座砲台該轉到哪裡，結果寫進 out；回傳 false = 沒有結果，不要用 out
     * * 每座砲台的轉軸位置不同，同一個目標要轉的角度也不同，所以要各算各的
     */
    boolean solve(TurretConfig turret, Solution out) {
        out.rateRadPerSec = 0.0;
        if (!hasSolution) return false;

        // 4-1 砲台轉軸的位置：機器中心 + 安裝偏移（轉成場地座標）
        double cos = Math.cos(robotHeadingRad), sin = Math.sin(robotHeadingRad);
        double offsetX = turret.offsetXInches * cos - turret.offsetYInches * sin;
        double offsetY = turret.offsetXInches * sin + turret.offsetYInches * cos;

        // 4-2 轉軸 → 目標的角度，再扣掉車頭方向
        double dx = targetXInches - robotXInches - offsetX;
        double dy = targetYInches - robotYInches - offsetY;
        double distance = Math.hypot(dx, dy);
        if (Double.isNaN(distance)) return false;                            // offset 還沒填
        if (distance < AimConstants.kMinAimDistanceInches) return true;      // 太近：沿用上一次的角度
        out.angleRad = SwerveMath.angleWrapRad(Math.atan2(dy, dx) - robotHeadingRad);

        // 4-3 角度變化速度 = 目標方位的變化 − 車子自轉
        double pivotVx = robotVxInPerSec - robotOmegaRadPerSec * offsetY;
        double pivotVy = robotVyInPerSec + robotOmegaRadPerSec * offsetX;
        out.rateRadPerSec = (dy * pivotVx - dx * pivotVy) / (distance * distance) - robotOmegaRadPerSec;
        return true;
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
            if (!hasHeading) robotOmegaRadPerSec = 0.0;
            return;
        }
        chooseTarget();
        if (hasSolution) updateDistance();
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

    /** 這一圈瞄準哪一點；座標還沒填時 hasSolution = false */
    private void chooseTarget() {
        targetXInches = customXInches;
        targetYInches = customYInches;
        if (Double.isNaN(targetXInches) || Double.isNaN(targetYInches)) {
            targetXInches = AimConstants.forAlliance(AimConstants.kBlueTargetXInches, alliance);
            targetYInches = AimConstants.forAlliance(AimConstants.kBlueTargetYInches, alliance);
        }
        hasSolution = !Double.isNaN(targetXInches) && !Double.isNaN(targetYInches);
    }

    /** 飛輪用的距離：從所有砲台轉軸的中間算（單砲台就是它自己的轉軸） */
    private void updateDistance() {
        double forward = 0.0, left = 0.0;
        for (TurretConfig turret : TurretConstants.kTurrets) {
            forward += turret.offsetXInches / TurretConstants.kTurrets.length;
            left += turret.offsetYInches / TurretConstants.kTurrets.length;
        }
        double cos = Math.cos(robotHeadingRad), sin = Math.sin(robotHeadingRad);
        double distance = Math.hypot(targetXInches - robotXInches - (forward * cos - left * sin),
                targetYInches - robotYInches - (forward * sin + left * cos));
        if (Double.isNaN(distance)) return;   // offset 還沒填
        distanceInches = distance;
        hasDistance = true;
    }

    // =====================================================================
    // 7. 內部類別 Solution
    // =====================================================================

    /** 一座砲台的瞄準結果；每座砲台自己留一份重複使用，不會每圈產生垃圾 */
    static final class Solution {
        double angleRad;         // 要轉到的角度 (rad，-π ~ π，相對車頭)
        double rateRadPerSec;    // 上面那個角度正在變化的速度 (rad/s)
    }
}
