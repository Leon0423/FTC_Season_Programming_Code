package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.config.PoseConfig;
import org.firstinspires.ftc.teamcode.config.util.TurretConfig;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;

/**
 * 瞄準目標：依聯盟與所在半場選目標，算出距離（給 Flywheel）與砲台角度（給 Turret）
 *
 * 檔案分區：
 *   1. 單例
 *   2. 欄位
 *   3. 目標選擇
 *   4. 瞄準結果
 *   5. 生命週期
 *   6. 內部類別：AimSolution（砲台幾何，Turret 的 AIM_POINT 也用同一份）
 */
public class AimTarget extends OpBehavior {
    // 機器人 |y| 超過此距離（inch）才切換半場，避免在中線附近來回跳
    private static final double SIDE_SWITCH_INCHES = 10.0;

    // =====================================================================
    // 1. 單例
    // =====================================================================

    private static final AimTarget m_instance = new AimTarget();

    static {
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    private AimTarget() {
    }

    public static AimTarget getInstance() {
        return m_instance;
    }

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private final AimSolution m_solution = new AimSolution();
    private Pose m_targetPose = null;
    private double m_side = 1.0;         // 目標半場：+1 = y 正側，-1 = y 負側
    private boolean m_solved = false;    // 這一圈是否已算過 m_solution

    // =====================================================================
    // 3. 目標選擇
    // =====================================================================

    /** 目前要瞄準的場地座標（inch）：紅方 x 取負；y 跟著機器人所在半場 */
    public Pose getTargetPose() {
        Follower follower = Drivetrain.getInstance().getFollower();
        if (follower != null) {
            double robotY = follower.pose().y();
            if (Math.abs(robotY) > SIDE_SWITCH_INCHES) {
                m_side = Math.signum(robotY);
            }
        }
        double x = PoseConfig.targetPose.x() * (OpModeStorage.team == OpModeStorage.Team.Red ? -1.0 : 1.0);
        double y = PoseConfig.targetPose.y() * m_side;
        // 座標真的改變才建立新的 Pose，避免每圈 GC
        if (m_targetPose == null || x != m_targetPose.x() || y != m_targetPose.y()) {
            m_targetPose = new Pose(x, y);
        }
        return m_targetPose;
    }

    // =====================================================================
    // 4. 瞄準結果（同一圈內只算一次）
    // =====================================================================

    /** 砲台軸心到目標的距離（inch）；沒有定位時為 0 */
    public double distance() {
        return solve().distanceInches;
    }

    /** 砲台要轉到的角度（rad，相對車頭，逆時針為正） */
    public double turretTheta() {
        return solve().turretRad;
    }

    /** 上述角度目前的變化率（rad/s），給砲台速度前饋 */
    public double turretRateRadPerSec() {
        return solve().turretRateRadPerSec;
    }

    private AimSolution solve() {
        Follower follower = Drivetrain.getInstance().getFollower();
        if (!m_solved && follower != null) {
            Pose target = getTargetPose();
            m_solution.solve(follower, Config.turretConfig, target.x(), target.y());
            m_solved = true;
        }
        return m_solution;
    }

    // =====================================================================
    // 5. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        m_targetPose = null;
        m_side = 1.0;
        m_solution.reset();
        m_solved = false;
    }

    @Override
    public void Start() {
        m_solved = false;
    }

    @Override
    public void Loop() {
        // * 只標記過期，等 Flywheel / Turret 要用時才算。
        // ! 不可在這裡先算：自動模式這時 Drivetrain 還沒更新定位，算出來會慢一圈
        m_solved = false;
    }

    @Override
    public void Stop() {
    }

    // =====================================================================
    // 6. 內部類別
    // =====================================================================

    /** 砲台軸心 → 場地目標點的距離、角度與角度變化率 */
    static final class AimSolution {
        double distanceInches;
        double turretRad;
        double turretRateRadPerSec;

        void reset() {
            distanceInches = 0.0;
            turretRad = 0.0;
            turretRateRadPerSec = 0.0;
        }

        void solve(Follower follower, TurretConfig config, double targetX, double targetY) {
            Pose robot = follower.pose();
            Velocity velocity = follower.velocity();

            // 6-1 砲台軸心相對機器人中心的偏移，轉成場地座標
            double cos = Math.cos(robot.heading());
            double sin = Math.sin(robot.heading());
            double offsetX = config.TURRET_OFFSET_X * cos - config.TURRET_OFFSET_Y * sin;
            double offsetY = config.TURRET_OFFSET_X * sin + config.TURRET_OFFSET_Y * cos;

            // 6-2 軸心 → 目標
            double dX = targetX - robot.x() - offsetX;
            double dY = targetY - robot.y() - offsetY;
            distanceInches = Math.hypot(dX, dY);
            // * 太靠近目標時角度沒有意義，沿用上一次的角度
            if (distanceInches < Math.max(1e-3, config.MIN_AIM_DISTANCE)) {
                turretRateRadPerSec = 0.0;
                return;
            }
            turretRad = AngleUnit.normalizeRadians(Math.atan2(dY, dX) - robot.heading());

            // 6-3 角度變化率 = 目標方位的變化率 − 車身轉速
            double pivotVx = velocity.vx - velocity.omega * offsetY;
            double pivotVy = velocity.vy + velocity.omega * offsetX;
            turretRateRadPerSec = (dY * pivotVx - dX * pivotVy) / (distanceInches * distanceInches)
                    - velocity.omega;
        }
    }
}
