package desktopsim;

import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;

/** 模擬「用手推車、擺正輪子、轉砲台」：調參網頁在練習模式的「替我推」「替我擺正」「替我拉」按鈕 */
final class HandPush {

    // =====================================================================
    // 1. 常數與欄位
    // =====================================================================

    private static final double kPushMps = 0.5;                              // 手推車的速度
    private static final double kTurnRadPerSec = Math.toRadians(120.0);      // 用手轉車頭的速度
    private static final double kWheelRadPerSec = Math.toRadians(180.0);     // 用手擺正輪子的速度
    private static final double kTurretRadPerSec = Math.toRadians(90.0);     // 手轉砲台的速度

    private final RobotPhysics physics;
    private volatile double forwardMeters = 0.0;       // 還要往前推多少
    private volatile double leftMeters = 0.0;          // 還要往左推多少
    private volatile double turnRad = 0.0;             // 車頭還要往左轉多少
    private volatile boolean aligning = false;         // true = 正在把四顆輪子擺正朝前
    private volatile double turretRad = Double.NaN;    // 砲台要拉到哪裡

    HandPush(RobotPhysics physics) {
        this.physics = physics;
    }

    // =====================================================================
    // 2. 收到按鈕
    // =====================================================================

    /** forward=100 或 left=100，單位 cm */
    void accept(String query) {
        if (query == null) return;
        switch (query) {
            case "forward=100": forwardMeters = 1.0; break;
            case "left=100": leftMeters = 1.0; break;
            case "turn=720": turnRad = 4 * Math.PI; break;
            case "wheels=front": aligning = true; break;
            case "turret=center": turretRad = 0.0; break;
            case "turret=left": turretRad = physics.turretMaxRad; break;
            case "turret=right": turretRad = physics.turretMinRad; break;
            default: break;
        }
    }

    // =====================================================================
    // 3. 每圈
    // =====================================================================

    void step(double loopSec) {
        double step = kPushMps * loopSec;
        double forward = Math.min(step, forwardMeters), left = Math.min(step, leftMeters);
        forwardMeters -= forward;
        leftMeters -= left;
        double turn = Math.min(kTurnRadPerSec * loopSec, turnRad);
        turnRad -= turn;
        physics.headingRad += turn;
        double cos = Math.cos(physics.headingRad), sin = Math.sin(physics.headingRad);
        physics.x += forward * cos - left * sin;
        physics.y += forward * sin + left * cos;
        if (aligning) {
            aligning = false;
            for (int i = 0; i < 4; i++) {
                double awayRad = SwerveMath.angleWrapRad(physics.wheelAngleRad[i]), maxRad = kWheelRadPerSec * loopSec;
                physics.wheelAngleRad[i] -= Math.max(-maxRad, Math.min(maxRad, awayRad));
                aligning |= Math.abs(awayRad) > maxRad;
            }
        }
        if (Double.isNaN(turretRad)) return;
        double maxStepRad = kTurretRadPerSec * loopSec, awayRad = turretRad - physics.turretAngleRad;
        physics.turretAngleRad += Math.max(-maxStepRad, Math.min(maxStepRad, awayRad));
        if (Math.abs(awayRad) <= maxStepRad) turretRad = Double.NaN;
    }
}
