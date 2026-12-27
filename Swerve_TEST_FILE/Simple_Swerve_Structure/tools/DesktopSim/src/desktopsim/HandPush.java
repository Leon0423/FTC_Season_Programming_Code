package desktopsim;

/**
 * 模擬「用手推車、用手轉砲台」：調參網頁在練習模式的「替我推」「替我拉」按鈕
 *
 * 檔案分區：
 *   1. 常數與欄位
 *   2. 收到按鈕
 *   3. 每圈
 */
final class HandPush {

    // =====================================================================
    // 1. 常數與欄位
    // =====================================================================

    private static final double kPushMps = 0.5;                              // 單位 m/s：手推車的速度
    private static final double kTurnRadPerSec = Math.toRadians(60.0);       // 單位 rad/s：用手轉車頭的速度
    private static final double kTurretRadPerSec = Math.toRadians(90.0);     // 單位 rad/s：手轉砲台的速度

    private final RobotPhysics physics;
    private volatile double forwardMeters = 0.0;       // 單位 m：還要往前推多少
    private volatile double leftMeters = 0.0;          // 單位 m：還要往左推多少
    private volatile double turnRad = 0.0;             // 單位 rad：車頭還要往左轉多少
    private volatile double turretRad = Double.NaN;    // 單位 rad：砲台要拉到哪裡，NaN = 手沒有碰砲台

    HandPush(RobotPhysics physics) {
        this.physics = physics;
    }

    // =====================================================================
    // 2. 收到按鈕
    // =====================================================================

    /** forward=100 或 left=100，單位 cm；turn=90 車頭往左轉 90°；turret=right、center、left 把砲台拉到底或拉回正中間 */
    void accept(String query) {
        if (query == null) return;
        switch (query) {
            case "forward=100": forwardMeters = 1.0; break;
            case "left=100": leftMeters = 1.0; break;
            case "turn=90": turnRad = Math.PI / 2; break;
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
        if (Double.isNaN(turretRad)) return;
        double maxStepRad = kTurretRadPerSec * loopSec, awayRad = turretRad - physics.turretAngleRad;
        physics.turretAngleRad += Math.max(-maxStepRad, Math.min(maxStepRad, awayRad));
        if (Math.abs(awayRad) <= maxStepRad) turretRad = Double.NaN;
    }
}
