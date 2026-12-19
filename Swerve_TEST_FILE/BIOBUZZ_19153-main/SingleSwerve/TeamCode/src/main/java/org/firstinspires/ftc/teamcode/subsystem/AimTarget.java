package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.config.PoseConfig;
import org.firstinspires.ftc.teamcode.config.util.TurretConfig;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;

public class AimTarget extends OpBehavior {
    private final TurretConfig config;

    private AimTarget(TurretConfig config) {
        this.config = config;
    }

    private static AimTarget m_instance;

    static {
        m_instance = new AimTarget(Config.turretConfig);
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    public static AimTarget getInstance() {
        return m_instance;
    }

    private static Follower follower;
    private static Pose targetPose = null;
    private double lastTargetX = Double.NaN;
    private double lastTargetY = Double.NaN;

    private double lastTurretTheta = 0.0;
    private double cachedDistance = 0.0;
    private boolean cacheValid = false;

    public void setTargetPose(Pose targetPose) {
        if (targetPose != null) {
            AimTarget.targetPose = targetPose;
            lastTargetX = targetPose.x();
            lastTargetY = targetPose.y();
            cacheValid = false;
        }
    }

    public Pose getTargetPose() {
        if (targetPose == null) {
            double baseX = PoseConfig.targetPose.x();
            double baseY = PoseConfig.targetPose.y();
            double tx = (OpModeStorage.team == OpModeStorage.Team.Red) ? -baseX : baseX;
            Follower f = getActiveFollower();
            double ry = (f != null) ? f.pose().y() : 0.0;
            double ty = (Math.abs(ry) > 10.0) ? Math.copySign(baseY, ry) : baseY;
            return new Pose(tx, ty);
        }
        return targetPose;
    }

    @Override
    public void Init() {
        follower = Drivetrain.getInstance().getFollower();
        lastTurretTheta = 0.0;
        cachedDistance = 0.0;
        cacheValid = false;
    }

    @Override
    public void Start() {
        follower = Drivetrain.getInstance().getFollower();
        lastTurretTheta = 0.0;
        cachedDistance = 0.0;
        cacheValid = false;
    }

    @Override
    public void Loop() {
        Follower f = getActiveFollower();
        if (f == null) {
            cacheValid = false;
            return;
        }

        Pose robotPose = f.pose();
        double baseX = PoseConfig.targetPose.x();
        double baseY = PoseConfig.targetPose.y();
        double targetX = (OpModeStorage.team == OpModeStorage.Team.Red) ? -baseX : baseX;
        double currentY = robotPose.y();

        // 僅在目標座標實際改變時才配置新的 Pose，避免每圈 GC
        double desiredY;
        if (targetPose == null) {
            desiredY = baseY;
        } else if (Math.abs(currentY) > 10.0) {
            desiredY = Math.copySign(baseY, currentY);
        } else {
            desiredY = lastTargetY;
        }

        if (targetPose == null || targetX != lastTargetX || desiredY != lastTargetY) {
            targetPose = new Pose(targetX, desiredY);
            lastTargetX = targetX;
            lastTargetY = desiredY;
        }

        // 每圈只算一次 cos / sin / hypot / atan2，供 Turret 與 Flywheel 共用快取
        updateAimCache(robotPose);
    }

    @Override
    public void Stop() {
        targetPose = null;
        follower = null;
        lastTargetX = Double.NaN;
        lastTargetY = Double.NaN;
        lastTurretTheta = 0.0;
        cachedDistance = 0.0;
        cacheValid = false;
    }

    private static Follower getActiveFollower() {
        if (follower != null) {
            return follower;
        }
        return Drivetrain.getInstance().getFollower();
    }

    private void updateAimCache(Pose robotPose) {
        if (robotPose == null || targetPose == null) {
            cachedDistance = 0.0;
            cacheValid = false;
            return;
        }
        double h = robotPose.heading();
        double cosH = Math.cos(h);
        double sinH = Math.sin(h);
        double turretX = robotPose.x() + config.TURRET_OFFSET_X * cosH - config.TURRET_OFFSET_Y * sinH;
        double turretY = robotPose.y() + config.TURRET_OFFSET_X * sinH + config.TURRET_OFFSET_Y * cosH;

        double dX = targetPose.x() - turretX;
        double dY = targetPose.y() - turretY;
        double dist = Math.hypot(dX, dY);
        cachedDistance = dist;

        if (dist >= config.MIN_AIM_DISTANCE) {
            lastTurretTheta = AngleUnit.normalizeRadians(Math.atan2(dY, dX) - h);
        }
        cacheValid = true;
    }

    public double distance() {
        if (!cacheValid) {
            Follower f = getActiveFollower();
            if (f != null) {
                updateAimCache(f.pose());
            }
        }
        return cachedDistance;
    }

    public double turretTheta() {
        if (!cacheValid) {
            Follower f = getActiveFollower();
            if (f != null) {
                updateAimCache(f.pose());
            }
        }
        return lastTurretTheta;
    }
}
