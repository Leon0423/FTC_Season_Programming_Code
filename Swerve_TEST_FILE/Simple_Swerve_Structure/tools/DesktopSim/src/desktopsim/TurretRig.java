package desktopsim;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

import java.util.function.LongSupplier;

/**
 * 示意用的一座砲台：單砲台用一個、雙砲台用兩個，各自有自己的轉軸位置與瞄準點
 *
 * * 控制跑的是 TeamCode 真正的 Turret；馬達、編碼器、兩端擋塊用 RobotPhysics 的砲台
 * ! 增益是配合模擬砲台的，不是 TurretConstants 的：這裡只看構造與跟隨的樣子，數字不要抄進程式
 * shortcut: 只支援 CR 型，跟 SimHardware 一樣；TurretConstants.kType 改成 SERVO 時不會轉
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 瞄準與推進時間
 *   4. 內部類別：Host
 */
final class TurretRig {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    static final double kEndDeg = 175.0;                   // 單位 deg：兩端的擋塊，實車約能轉 350°
    private static final double kMinDistanceMeters = 0.03; // 離目標這麼近時角度沒有意義，沿用上一次的

    double xInches, yInches;                               // 轉軸相對車子中心（前為正、左為正）
    double targetDeg = Double.NaN;                         // 單位 deg，相對車頭；NaN = 沒有在瞄準
    double distanceMeters = Double.NaN;                    // 轉軸到目標
    double aimXInches = Double.NaN, aimYInches = Double.NaN;   // 正在瞄場地上的哪一點

    private final RobotPhysics physics = new RobotPhysics();   // 只用到裡面的砲台
    private final SimHardware hardware;
    private final Turret turret = new Turret(null);
    private long lastStepNanos;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    TurretRig(double xInches, double yInches) {
        this.xInches = xInches;
        this.yInches = yInches;
        LongSupplier clock = SwerveModule.nanoClock;
        hardware = new SimHardware(physics, 1);
        SwerveModule.nanoClock = clock;   // ! SimHardware 會把時鐘換成自己的，要換回車子那一個
        physics.turretMinRad = Math.toRadians(-kEndDeg);
        physics.turretMaxRad = Math.toRadians(kEndDeg);
        physics.turretMaxRadPerSec = Math.toRadians(800.0);   // 示意用的快伺服；Driver Hub、調參練習的砲台維持 400

        OpObject host = new Host();
        host.hardwareMap = hardware;
        host.RegisterBehavior(turret);
        turret.Init();
        turret.setGains(1.2, 0.06, 0.035, 0.045);
        turret.setRange(TurretConstants.kEncoderOffsetDeg, -kEndDeg, kEndDeg);
        turret.Start();
    }

    // =====================================================================
    // 3. 瞄準與推進時間
    // =====================================================================

    /** 轉軸相對車子中心的偏移 {x, y}，轉成場地方向（單位 m） */
    private double[] offsetMeters(Pose2d robot) {
        double x = DistanceUnit.INCH.toMeters(xInches), y = DistanceUnit.INCH.toMeters(yInches);
        double cos = Math.cos(robot.getHeading()), sin = Math.sin(robot.getHeading());
        return new double[]{x * cos - y * sin, x * sin + y * cos};
    }

    /** 轉軸在場地上的位置 {x, y}（單位 in） */
    double[] pivotInches(Pose2d robot) {
        double[] offset = offsetMeters(robot);
        return new double[]{DistanceUnit.METER.toInches(robot.getX() + offset[0]), DistanceUnit.METER.toInches(robot.getY() + offset[1])};
    }

    /** 瞄準場地上的一點（單位 m、m/s、rad/s，場地座標）；算法跟 AimTarget 6-2 ~ 6-4 一樣，只是轉軸位置用自己的 */
    void aimAt(double targetX, double targetY, Pose2d robot, double vx, double vy, double omegaRadPerSec) {
        aimXInches = DistanceUnit.METER.toInches(targetX);
        aimYInches = DistanceUnit.METER.toInches(targetY);
        // 3-1 轉軸在場地上的偏移
        double[] offset = offsetMeters(robot);
        double offsetX = offset[0], offsetY = offset[1];

        // 3-2 轉軸 → 目標
        double dx = targetX - robot.getX() - offsetX, dy = targetY - robot.getY() - offsetY;
        distanceMeters = Math.hypot(dx, dy);
        double rateRadPerSec = 0.0;
        if (distanceMeters >= kMinDistanceMeters) {
            targetDeg = Math.toDegrees(Math.atan2(dy, dx) - robot.getHeading());
            targetDeg -= 360.0 * Math.round(targetDeg / 360.0);
            // 3-3 目標方位的變化 − 車子自轉
            double pivotVx = vx - omegaRadPerSec * offsetY, pivotVy = vy + omegaRadPerSec * offsetX;
            rateRadPerSec = (dy * pivotVx - dx * pivotVy) / (distanceMeters * distanceMeters) - omegaRadPerSec;
        }
        if (Double.isNaN(targetDeg)) return;
        turret.turnToRobotAngle(targetDeg, Math.toDegrees(rateRadPerSec));
    }

    /** 不瞄準，停止出力 */
    void turnOff() {
        targetDeg = distanceMeters = aimXInches = aimYInches = Double.NaN;
        turret.turnOff();
    }

    /** 跑一圈。! 有 OpMode 在跑時，要等它停在 telemetry.update() 才能呼叫：Debug 是大家共用的 */
    void step(double loopSec) {
        boolean logCycle = Debug.isLogCycle();
        Debug.setLogCycle(false);         // 示意的砲台不可以把文字寫進 OpMode 的畫面
        // * 沒顯示的那一組不會跑，時鐘卻一直走：隔太久才接著跑要重新計時，不然會被當成卡住而停 1 秒
        long now = SwerveModule.nanoClock.getAsLong();
        if (now - lastStepNanos > 200_000_000L) turret.resetStall();
        lastStepNanos = now;
        turret.Loop();
        Debug.setLogCycle(logCycle);
        hardware.advance(loopSec);
    }

    double getAngleDeg() {
        return Math.toDegrees(physics.turretAngleRad);
    }

    // =====================================================================
    // 4. 內部類別
    // =====================================================================

    /** 什麼都不做的 OpMode：只是讓 Turret 找得到 hardwareMap */
    static final class Host extends OpObject {
        @Override
        public void Init() {
        }

        @Override
        public void Start() {
        }

        @Override
        public void Loop() {
        }

        @Override
        public void Stop() {
        }
    }
}
