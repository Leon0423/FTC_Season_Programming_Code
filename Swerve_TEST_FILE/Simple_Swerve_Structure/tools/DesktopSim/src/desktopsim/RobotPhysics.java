package desktopsim;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;

/**
 * 四輪 Swerve 的物理模型（單位 SI；場地座標 +x 前、+y 左、逆時針為正；輪子順序 FL, FR, BL, BR）
 * ! 1-1 的數字都是「假設值」，不是實車量測：拿來比較兩種寫法誰比較好可以，絕對數字要以實車為準
 */
public final class RobotPhysics {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 物理參數（假設值）
    // TODO: 實車量到之後換掉：總重、重心高度、驅動摩擦（網頁量到的 kS）；換伺服要重量起動與全速功率
    public double massKg = 12.0;
    public double inertiaKgM2 = 0.30;
    public double tireMu = 0.9;
    public double cgHeightMeters = 0.15;
    public double stallForceNewtons = 36.7;
    public double stallAmps = 9.2;                   // 每顆馬達 12 V 堵轉電流
    public double rotorMassKg = 1.2;
    public double driveFrictionPower = 0.06;         // 動摩擦，換算成功率
    public double driveStictionPower = 0.08;         // 靜摩擦，換算成功率
    public double batteryOpenVolts = 12.8;
    public double batteryOhms = 0.10;
    public boolean hubCoasts = true;                 // true = 同方向小功率只滑行（REV Hub）
    public final double[] servoBreakaway = {0.07, 0.07, 0.07, 0.07};   // 各顆伺服起動功率
    public final double[] servoFullPower = {0.34, 0.34, 0.34, 0.34};   // 各顆伺服達到全速的功率
    public double servoMaxRadPerSec = ModuleConstants.kServoMaxRadPerSec;   // 最高轉速用官方規格
    public double servoTauSec = 0.060;               // 伺服跟上新轉速的時間
    public double servoFrameSec = 0.020;             // PWM 更新週期

    // 1-1-1 飛輪與砲台（假設值，調參練習用）
    public double flywheelFreeRpm = 6000.0;
    public double flywheelFrictionPower = 0.05;      // 摩擦，換算成功率
    public double flywheelTauSec = 1.0;              // 飛輪多重
    public double ballDropRpm = 450.0;               // 一顆球帶走多少轉速
    public double turretBreakaway = 0.06;            // 砲台伺服起動功率
    public double turretFullPower = 0.45;            // 達到全速的功率
    public double turretMaxRadPerSec = Math.toRadians(400.0);
    public double turretMinRad = Double.NEGATIVE_INFINITY;   // 兩端的擋塊
    public double turretMaxRad = Double.POSITIVE_INFINITY;
    public double turretTauSec = 0.09;               // 砲台比輪子重
    public double turretServoLagSec = 0.08;

    // 1-2 輸入（功率 -1 ~ 1，已經是「輪子方向」：硬體反轉在 SimHardware 處理掉）
    public final double[] drivePower = new double[4];
    public final double[] turnPower = new double[4];
    public final boolean[] driveBrake = {true, true, true, true};
    public final double[] driveStrength = {1, 1, 1, 1};     // 故障注入：馬達力量倍率
    public final boolean[] servoJammed = new boolean[4];    // 故障注入：轉向卡死
    public double pushXNewtons, pushYNewtons;               // 外力（被推）
    public double fieldMeters = 0.0;                        // 場地邊長

    // 1-2-1 飛輪與砲台的輸入
    public boolean flywheelEnabled = false;                 // false = 斷電滑行
    public boolean flywheelClosedLoop = true;               // true = 馬達內建的轉速控制
    public double flywheelPower;                            // 直接給功率時用
    public double flywheelTargetTicksPerSec;
    public double flywheelP, flywheelF;
    public double flywheelTicksPerRev = 28.0;
    public boolean feeding = false;                         // 送球輪正在把球推進飛輪
    public double turretPower;
    public double turretServoRad = Double.NaN;

    // 1-3 狀態
    public double tSec;
    public double x, y, headingRad;
    public double vx, vy, omega;                     // 場地座標
    public final double[] wheelAngleRad = new double[4];     // 連續值
    public final double[] wheelTurnRate = new double[4];     // rad/s
    public final double[] wheelMps = new double[4];          // 輪緣速度

    public double flywheelRpm;
    public double flywheelMeasuredTicksPerSec;
    public double turretAngleRad, turretRateRadPerSec;

    // 1-4 量測（給檢查用）
    public double batteryVolts = 12.8, batteryAmps;
    public double accelMps2;                         // 目前加速度大小
    public double peakAccelMps2, minBatteryVolts = 99, peakAmps;
    public final double[] wheelSlipMps = new double[4];   // 每顆輪子跟地面的速度差
    public double slipMeters;                        // 四輪平均累積打滑距離
    public double tipSec;

    // 1-5 內部
    private static final double kStepSec = 0.00025;  // 積分步長
    private static final double kSlipRefMps = 0.06;  // 滑動速度多大時摩擦力飽和
    private static final double kGravity = 9.81;
    private static final double kWallStiffness = 20000;   // 單位 N/m，牆壁硬度
    private static final double kWallDamping = 800;       // 單位 N/(m/s)，撞牆不會彈回來
    private final double[] appliedTurnPower = new double[4];   // PWM 週期內真正輸出的功率
    private double appliedTurretPower;
    private double nextFrameSec = 0;
    private static final double kHubLoopSec = 0.010;
    private final double[] flywheelTicks = new double[6];
    private double flywheelPositionTicks, flywheelHubPower, nextHubSec;
    private double nextBallSec;
    private static final double[] kBallGapSec = {0.55, 0.30, 0.80, 0.40, 0.65};
    private int ballCount = 0;
    private double accelFx, accelFy;

    // =====================================================================
    // 2. 推進時間
    // =====================================================================

    /** 往前推進 dtSec 秒 */
    public void step(double dtSec) {
        int n = Math.max(1, (int) Math.round(dtSec / kStepSec));
        for (int i = 0; i < n; i++) subStep(dtSec / n);
    }

    /** 清掉峰值統計 */
    public void resetPeaks() {
        peakAccelMps2 = peakAmps = slipMeters = tipSec = 0;
        minBatteryVolts = batteryVolts;
    }

    /** 把車子放到指定位置：速度歸零、輪子轉回正前方（時間繼續走，不歸零） */
    public void place(double xMeters, double yMeters, double headingRad) {
        x = xMeters;
        y = yMeters;
        this.headingRad = headingRad;
        vx = vy = omega = 0.0;
        for (int i = 0; i < 4; i++) wheelAngleRad[i] = wheelTurnRate[i] = wheelMps[i] = 0.0;
        accelFx = accelFy = 0.0;
        resetPeaks();
    }

    /** 加速度超過這個值，車子可能會翹起來 (m/s²) */
    public double tipLimitMps2() {
        return kGravity * (DriveConstants.kWheelBaseMeters / 2) / cgHeightMeters;
    }

    /** 第 i 顆輪子相對車子中心的位置 (m) */
    static double wheelX(int i) {
        return (i < 2 ? 1 : -1) * DriveConstants.kWheelBaseMeters / 2;
    }

    static double wheelY(int i) {
        return (i % 2 == 0 ? 1 : -1) * DriveConstants.kTrackWidthMeters / 2;
    }

    // =====================================================================
    // 3. 內部計算
    // =====================================================================

    private void subStep(double dt) {
        // 3-1 轉向伺服：PWM 每 20 ms 才拿到新功率
        if (tSec >= nextFrameSec) {
            System.arraycopy(turnPower, 0, appliedTurnPower, 0, 4);
            appliedTurretPower = turretPower;
            nextFrameSec = Math.max(nextFrameSec + servoFrameSec, tSec);
        }

        // 3-2 車身座標速度
        double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
        double forward = vx * cos + vy * sin;
        double left = -vx * sin + vy * cos;
        double fx = 0, fy = 0, torque = 0, amps = 0.5;   // 0.5 A：Hub 本身
        double normal = massKg * kGravity / 4;
        double voltRatio = batteryVolts / DriveConstants.kNominalVoltageVolts;

        for (int i = 0; i < 4; i++) {
            // 3-3 轉向角度
            wheelTurnRate[i] = servoJammed[i] ? 0.0 : servoRate(wheelTurnRate[i], appliedTurnPower[i],
                    servoBreakaway[i], servoFullPower[i], servoMaxRadPerSec, servoTauSec, dt);
            wheelAngleRad[i] += wheelTurnRate[i] * dt;

            // 3-4 輪胎：輪緣與地面的速度差 → 摩擦力（摩擦圓）
            double groundX = forward - omega * wheelY(i);
            double groundY = left + omega * wheelX(i);
            double ex = Math.cos(wheelAngleRad[i]), ey = Math.sin(wheelAngleRad[i]);
            double slipLong = wheelMps[i] - (groundX * ex + groundY * ey);
            double slipLat = -(-groundX * ey + groundY * ex);
            double slip = Math.hypot(slipLong, slipLat);
            double grip = tireMu * normal / Math.max(slip, kSlipRefMps);
            double forceLong = grip * slipLong, forceLat = grip * slipLat;
            wheelSlipMps[i] = slip;
            if (slip > kSlipRefMps) slipMeters += (slip - kSlipRefMps) * dt / 4;

            // 3-5 馬達推力（換算到輪緣）
            double power = drivePower[i];
            double emf = wheelMps[i] / DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
            double net;
            if (power == 0.0) {
                net = driveBrake[i] ? -emf : 0.0;
            } else {
                net = power * voltRatio - emf;
                // ! REV Hub：同方向但低於反電動勢時沒有煞車力
                if (hubCoasts && power * emf > 0 && net * power < 0) net = 0.0;
            }
            net *= driveStrength[i];
            amps += Math.max(0.0, net * power) * stallAmps;   // 只有馬達吃電時才算電池電流

            // 3-6 輪子轉速（含靜摩擦）
            double drive = net * stallForceNewtons - forceLong;
            double next = wheelMps[i] + drive / rotorMassKg * dt;
            double friction = (Math.abs(wheelMps[i]) < 0.002 ? driveStictionPower : driveFrictionPower)
                    * stallForceNewtons / rotorMassKg * dt;
            wheelMps[i] = Math.abs(next) <= friction ? 0.0 : next - Math.signum(next) * friction;

            double bodyFx = forceLong * ex - forceLat * ey;
            double bodyFy = forceLong * ey + forceLat * ex;
            fx += bodyFx;
            fy += bodyFy;
            torque += wheelX(i) * bodyFy - wheelY(i) * bodyFx;
        }

        amps += stepMechanisms(dt, voltRatio);

        // 3-7 車體運動
        double ax = (fx * cos - fy * sin + pushXNewtons + wallForce(x, vx, halfSpan(headingRad))) / massKg;
        double ay = (fx * sin + fy * cos + pushYNewtons + wallForce(y, vy, halfSpan(headingRad - Math.PI / 2))) / massKg;
        vx += ax * dt;
        vy += ay * dt;
        omega += torque / inertiaKgM2 * dt;
        x += vx * dt;
        y += vy * dt;
        headingRad += omega * dt;
        tSec += dt;

        // 3-8 電池與量測
        batteryAmps += (amps - batteryAmps) * dt / 0.002;
        batteryVolts = batteryOpenVolts - batteryAmps * batteryOhms;
        accelFx += (ax - accelFx) * dt / 0.02;
        accelFy += (ay - accelFy) * dt / 0.02;
        accelMps2 = Math.hypot(accelFx, accelFy);
        if (accelMps2 > tipLimitMps2()) tipSec += dt;
        peakAccelMps2 = Math.max(peakAccelMps2, accelMps2);
        peakAmps = Math.max(peakAmps, batteryAmps);
        minBatteryVolts = Math.min(minBatteryVolts, batteryVolts);
    }

    /** 連續旋轉伺服過了 dt 秒之後的轉速 (rad/s) */
    private static double servoRate(double rate, double power, double dead, double fullPower,
                                    double maxRadPerSec, double tauSec, double dt) {
        double full = Math.max(fullPower, dead + 0.05);
        double frictionRate = maxRadPerSec * dead / (full - dead);
        double pushRate = Math.max(-1.0, Math.min(1.0, power / full)) * (maxRadPerSec + frictionRate);
        double nextRate = rate + (pushRate - rate) * dt / tauSec;
        double frictionStep = frictionRate * dt / tauSec;
        return Math.abs(nextRate) <= frictionStep ? 0.0 : nextRate - Math.signum(nextRate) * frictionStep;
    }

    /** 車子朝 headingRad 時，中心到最前緣（場地 x 方向）多遠 (m)；y 方向給 headingRad - 90° */
    static double halfSpan(double headingRad) {
        return (Math.abs(Math.cos(headingRad)) * DriveConstants.kRobotLengthMeters + Math.abs(Math.sin(headingRad)) * DriveConstants.kRobotWidthMeters) / 2;
    }

    /** true = 這個位置整台車都在場地裡（容許 2 cm） */
    static boolean isInsideField(double x, double y, double headingRad, double fieldMeters) {
        double reachX = halfSpan(headingRad) - 0.02, reachY = halfSpan(headingRad - Math.PI / 2) - 0.02;
        return x > reachX && x < fieldMeters - reachX && y > reachY && y < fieldMeters - reachY;
    }

    /** 牆壁的推力 (N)：車身陷進牆裡才有，只會往場內推 */
    private double wallForce(double position, double velocity, double halfMeters) {
        if (fieldMeters <= 0.0) return 0.0;
        double low = halfMeters - position;                    // > 0：碰到 0 那面牆
        double high = position - (fieldMeters - halfMeters);   // > 0：碰到另一面牆
        if (low > 0) return Math.max(0.0, low * kWallStiffness - velocity * kWallDamping);
        if (high > 0) return Math.min(0.0, -high * kWallStiffness - velocity * kWallDamping);
        return 0.0;
    }

    // =====================================================================
    // 4. 內部計算：飛輪與砲台
    // =====================================================================

    /** 回傳飛輪馬達吃掉的電流 (A) */
    private double stepMechanisms(double dt, double voltRatio) {
        // 4-1 砲台：SERVO 型由伺服自己轉過去，最快也只有最高轉速
        if (!Double.isNaN(turretServoRad)) {
            double wanted = (turretServoRad - turretAngleRad) / turretServoLagSec;
            wanted = Math.max(-turretMaxRadPerSec, Math.min(turretMaxRadPerSec, wanted));
            turretRateRadPerSec += (wanted - turretRateRadPerSec) * dt / (turretServoLagSec / 4.0);   // 除以 4 = 剛好不會衝過頭
            turretAngleRad += turretRateRadPerSec * dt;
        } else {
            stepTurretByPower(dt);
        }

        // 4-2 Hub 內建的轉速控制：數最近 50 ms 走了幾格，算出功率
        if (tSec >= nextHubSec) {
            nextHubSec = Math.max(nextHubSec + kHubLoopSec, tSec);
            System.arraycopy(flywheelTicks, 1, flywheelTicks, 0, flywheelTicks.length - 1);
            flywheelTicks[flywheelTicks.length - 1] = Math.floor(flywheelPositionTicks);
            flywheelMeasuredTicksPerSec = (flywheelTicks[flywheelTicks.length - 1] - flywheelTicks[0])
                    / (kHubLoopSec * (flywheelTicks.length - 1));
            double output = (flywheelF * flywheelTargetTicksPerSec
                    + flywheelP * (flywheelTargetTicksPerSec - flywheelMeasuredTicksPerSec)) / 32767.0;
            flywheelHubPower = Math.max(-1.0, Math.min(1.0, output));
        }

        // 4-3 飛輪轉速
        double power = !flywheelEnabled ? 0.0 : flywheelClosedLoop ? flywheelHubPower : flywheelPower;
        double emf = flywheelRpm / flywheelFreeRpm;
        double net = power == 0.0 ? 0.0 : power * voltRatio - emf;
        if (hubCoasts && power * emf > 0 && net * power < 0) net = 0.0;
        double nextRpm = flywheelRpm + net * flywheelFreeRpm * dt / flywheelTauSec;
        double friction = flywheelFrictionPower * flywheelFreeRpm * dt / flywheelTauSec;
        flywheelRpm = Math.abs(nextRpm) <= friction ? 0.0 : nextRpm - Math.signum(nextRpm) * friction;
        flywheelPositionTicks += flywheelRpm / 60.0 * flywheelTicksPerRev * dt;

        // 4-4 送球：送多久就一直有球
        if (!feeding) {
            nextBallSec = tSec + 0.35;
        } else if (tSec >= nextBallSec) {
            nextBallSec = tSec + kBallGapSec[ballCount++ % kBallGapSec.length];
            flywheelRpm = Math.max(0.0, flywheelRpm - ballDropRpm);
        }
        return Math.max(0.0, net * power) * stallAmps;
    }

    private void stepTurretByPower(double dt) {
        turretRateRadPerSec = servoRate(turretRateRadPerSec, appliedTurretPower,
                turretBreakaway, turretFullPower, turretMaxRadPerSec, turretTauSec, dt);
        turretAngleRad += turretRateRadPerSec * dt;
        if (turretAngleRad < turretMinRad || turretAngleRad > turretMaxRad) {
            turretAngleRad = Math.max(turretMinRad, Math.min(turretMaxRad, turretAngleRad));
            turretRateRadPerSec = 0.0;
        }
    }
}
