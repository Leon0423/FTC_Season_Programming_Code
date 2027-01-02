package desktopsim;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

import java.util.function.LongSupplier;

/**
 * 示意用的一座砲台：單砲台用一個、雙砲台用兩個，各自有自己的轉軸位置與瞄準點
 * ! CR 型的增益是配合模擬砲台的，不是 TurretConstants 的：這裡只看構造與跟隨的樣子，數字不要抄進程式
 */
final class TurretRig {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private static final double kEndDeg = 175.0;           // 單位 deg：CR 型兩端還沒量時用的擋塊

    double xInches, yInches;
    double targetDeg = Double.NaN;                         // 相對車頭
    double distanceInches = Double.NaN;                    // 球要飛多遠
    double aimXInches = Double.NaN, aimYInches = Double.NaN;   // 正在瞄場地上的哪一點

    private final RobotPhysics physics = new RobotPhysics();   // 只用到裡面的砲台
    private final SimHardware hardware;
    private final Turret turret;
    private final AimTarget aim;
    private final boolean ownsAim;   // ! aim.Loop() 一圈只能跑一次：雙砲台時只有第一座跑
    private long lastStepNanos;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /** config 只用伺服那幾項 */
    TurretRig(TurretConfig config, double xInches, double yInches) {
        this(null, config, xInches, yInches);
    }

    /** 自動路徑的動畫用：跟 Swerve_TeleOp 一樣是 AimTarget + autoAim()，之後只要每圈呼叫 step() */
    TurretRig(AimTarget aim) {
        this(aim, TurretConstants.kMain, TurretConstants.kOffsetXInches, TurretConstants.kOffsetYInches);
    }

    static TurretRig[] forSingleFilm(AimTarget aim) {
        return new TurretRig[]{new TurretRig(aim)};
    }

    /** 自動路徑的動畫用：單砲台一座，雙砲台兩座共用一個 AimTarget */
    static TurretRig[] forFilm(AimTarget aim, boolean dual, boolean twoPoints, double gapInches) {
        if (!dual) return forSingleFilm(aim);
        aim.setPair(twoPoints, gapInches);
        TurretConfig a = TurretConstants.kPairA, b = TurretConstants.kPairB;
        return new TurretRig[]{new TurretRig(aim, a, a.offsetXInches, a.offsetYInches),
                new TurretRig(aim, b, b.offsetXInches, b.offsetYInches, false)};
    }

    private TurretRig(AimTarget aim, TurretConfig config, double xInches, double yInches) {
        this(aim, config, xInches, yInches, true);
    }

    private TurretRig(AimTarget aim, TurretConfig config, double xInches, double yInches, boolean ownsAim) {
        this.aim = aim;
        this.ownsAim = ownsAim;
        turret = new Turret(aim, config);
        this.xInches = xInches;
        this.yInches = yInches;
        LongSupplier clock = SwerveModule.nanoClock;
        hardware = new SimHardware(physics, 1, config);
        SwerveModule.nanoClock = clock;   // ! SimHardware 會把時鐘換成自己的，要換回車子那一個
        boolean measured = config.maxAngleDeg - config.minAngleDeg != 360.0;
        double minDeg = measured ? config.minAngleDeg : -kEndDeg, maxDeg = measured ? config.maxAngleDeg : kEndDeg;
        physics.turretMinRad = Math.toRadians(minDeg - 5.0);
        physics.turretMaxRad = Math.toRadians(maxDeg + 5.0);
        physics.turretMaxRadPerSec = Math.toRadians(800.0);   // 示意用的快伺服

        OpObject host = new Host();
        host.hardwareMap = hardware;
        if (aim != null && ownsAim) {
            host.RegisterBehavior(aim);   // ! 要比 turret 先掛
            aim.Init();
        }
        host.RegisterBehavior(turret);
        turret.Init();
        turret.setGains(1.2, 0.06, 0.035, 0.045);
        turret.setRange(config.encoderOffsetDeg, minDeg, maxDeg);
        turret.Start();
        if (aim != null) turret.autoAim();
    }

    /** 單位 deg：離正前方多遠就轉不到；NaN = 每個方向都轉得到 */
    static double endDeg(TurretConfig config) {
        return config.maxAngleDeg - config.minAngleDeg > 360.0 ? Double.NaN : kEndDeg;
    }

    // =====================================================================
    // 3. 瞄準與推進時間
    // =====================================================================

    /** 瞄準場地上的一點 */
    void aimAt(double[] point, AimTarget.RobotState robot) {
        aimXInches = point[0];
        aimYInches = point[1];
        double[] aim = robot.aimFrom(robot.pivot(xInches, yInches), point);
        distanceInches = aim[2];
        if (!Double.isNaN(aim[0])) targetDeg = Math.toDegrees(aim[0]);   // 離得太近時沿用上一次的
        if (!Double.isNaN(targetDeg)) turret.turnToRobotAngle(targetDeg, Math.toDegrees(aim[1]));
    }

    /** 不瞄準，停止出力 */
    void turnOff() {
        targetDeg = distanceInches = aimXInches = aimYInches = Double.NaN;
        turret.turnOff();
    }

    /** 跑一圈 */
    void step(double loopSec) {
        boolean logCycle = Debug.isLogCycle();
        Debug.setLogCycle(false);
        long now = SwerveModule.nanoClock.getAsLong();
        if (now - lastStepNanos > 200_000_000L) turret.resetStall();
        lastStepNanos = now;
        if (aim != null && ownsAim) aim.Loop();
        turret.Loop();
        Debug.setLogCycle(logCycle);
        hardware.advance(loopSec);
    }

    /** 只給有 AimTarget 的用：動畫一點裡砲台的那 9 個數字，順序見 SwerveDesktopSim.filmRow() */
    double[] filmValues() {
        double deg = Math.toDegrees(physics.turretAngleRad) - turret.getAngleTrimDeg(), offDeg = Math.IEEEremainder(turret.getTargetDeg() - deg, 360.0);
        double[] drift = turret.getTarget().getDrift(), point = turret.getTarget().getPoint();
        return new double[]{xInches, yInches, deg, offDeg, DistanceUnit.INCH.toCm(turret.getTarget().getDistanceInches()), drift[0], drift[1], point[0], point[1]};
    }

    /** 單位 deg，-180 ~ 180 */
    double getAngleDeg() {
        return Math.toDegrees(SwerveMath.angleWrapRad(physics.turretAngleRad));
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
