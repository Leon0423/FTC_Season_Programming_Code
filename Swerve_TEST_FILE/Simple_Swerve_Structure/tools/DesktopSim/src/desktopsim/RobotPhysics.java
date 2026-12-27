package desktopsim;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;

/**
 * 四輪 Swerve 的物理模型（單位 SI；場地座標 +x 前、+y 左、逆時針為正；輪子順序 FL, FR, BL, BR）
 *
 * 有模擬的東西：
 *   - 車體：質量、轉動慣量
 *   - 輪胎：摩擦圓（縱向 + 側向合力不超過 μN），超過就打滑
 *   - 驅動馬達：扭力 = 堵轉 × (功率 × 電壓 − 反電動勢)，加上轉子慣量、靜摩擦與動摩擦
 *   - REV Hub 驅動晶片：功率跟轉向相同但低於反電動勢 → 只滑行；功率 0 = BRAKE；反向 = 煞車
 *   - 電池：內阻造成壓降
 *   - 轉向伺服：摩擦（起動功率）、一階延遲、PWM 每 20 ms 才更新一次
 *   - 飛輪：轉動慣量、摩擦、球帶走的轉速，加上馬達內建的轉速控制（REV Hub 的 PIDF）
 *   - 砲台：跟轉向伺服同一種模型，只是比較重、比較慢
 *   - 場地四面牆（可以關掉；中間的得分架沒有模擬，車子會直接穿過去）
 *
 * ! 1-1 的數字都是「假設值」，不是實車量測：拿來比較兩種寫法誰比較好可以，絕對數字要以實車為準
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 推進時間
 *   3. 內部計算：底盤
 *   4. 內部計算：飛輪與砲台
 */
public final class RobotPhysics {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 物理參數（假設值）
    // TODO: 實車量到之後換掉：總重、重心高度、驅動摩擦（網頁量到的 kS）、伺服起動與全速功率（斜坡測試）
    public double massKg = 12.0;
    public double inertiaKgM2 = 0.30;
    public double tireMu = 0.9;
    public double cgHeightMeters = 0.15;             // 重心高度，只用來算「會不會翹起來」
    public double stallForceNewtons = 36.7;          // 每輪 12 V 堵轉推力 = 0.144 N·m × 7.5 × 0.85 / 0.025 m
    public double stallAmps = 9.2;                   // 每顆馬達 12 V 堵轉電流
    public double rotorMassKg = 1.2;                 // 每輪：馬達轉子換算到輪緣的等效質量
    public double driveFrictionPower = 0.06;         // 動摩擦，換算成功率
    public double driveStictionPower = 0.08;         // 靜摩擦，換算成功率
    public double batteryOpenVolts = 12.8;
    public double batteryOhms = 0.10;
    public boolean hubCoasts = true;                 // true = 同方向小功率只滑行（REV Hub）；false = 會煞車
    // * 伺服這幾個是照實車手感反推的：P 0.125 ~ 0.15 又快又穩、P 0.2 左右會衝過頭，要同時符合這兩點
    // * 重點是「小功率就轉很快」：P 0.125 轉 90° 也只給得出約 0.3 的功率，0.5 才全速的話，輪子到位時間會變成約兩倍
    // * 網路上別隊實測 Axon MINI+：地墊上 0.05 起動、0.3 就到九成轉速，跟這裡的推測接近
    public final double[] servoBreakaway = {0.04, 0.04, 0.04, 0.04};   // 各顆伺服起動功率
    public double servoFullPower = 0.20;             // 伺服達到全速的功率
    public double servoMaxRadPerSec = ModuleConstants.kServoMaxRadPerSec;   // 最高轉速用官方規格
    public double servoTauSec = 0.060;               // 單位 s：伺服跟上新轉速的時間
    public double servoFrameSec = 0.020;             // PWM 更新週期

    // 1-1-1 飛輪與砲台（假設值，調參練習用）
    public double flywheelFreeRpm = 6000.0;          // 單位 RPM：12 V、沒有阻力時的最高轉速
    public double flywheelFrictionPower = 0.05;      // 摩擦，換算成功率
    public double flywheelTauSec = 1.0;              // 單位 s：飛輪多重，越大加速越慢
    public double ballDropRpm = 450.0;               // 單位 RPM：一顆球帶走多少轉速
    public double turretBreakaway = 0.06;            // 砲台伺服起動功率
    public double turretFullPower = 0.45;            // 達到全速的功率
    public double turretMaxRadPerSec = Math.toRadians(400.0);
    public double turretMinRad = Double.NEGATIVE_INFINITY;   // 單位 rad：兩端的擋塊，轉到這裡就停；無限 = 沒有擋塊
    public double turretMaxRad = Double.POSITIVE_INFINITY;
    public double turretTauSec = 0.09;               // 單位 s：砲台比輪子重，跟上新轉速比較慢

    // 1-2 輸入（功率 -1 ~ 1，已經是「輪子方向」：硬體反轉在 SimHardware 處理掉）
    public final double[] drivePower = new double[4];
    public final double[] turnPower = new double[4];
    public final boolean[] driveBrake = {true, true, true, true};
    public final double[] driveStrength = {1, 1, 1, 1};     // 故障注入：馬達力量倍率
    public final boolean[] servoJammed = new boolean[4];    // 故障注入：轉向卡死
    public double pushXNewtons, pushYNewtons;               // 外力（被推）
    public double fieldMeters = 0.0;                        // 場地邊長，四面牆在 0 與 fieldMeters；0 = 沒有牆

    // 1-2-1 飛輪與砲台的輸入；轉速正 = 射球方向，砲台功率正 = 逆時針
    public boolean flywheelEnabled = false;                 // false = 斷電滑行
    public boolean flywheelClosedLoop = true;               // true = 馬達內建的轉速控制
    public double flywheelPower;                            // 直接給功率時用
    public double flywheelTargetTicksPerSec;
    public double flywheelP, flywheelF;                     // 單位同 SDK：32767 = 全功率
    public double flywheelTicksPerRev = 28.0;
    public boolean feeding = false;                         // 送球輪正在把球推進飛輪
    public double turretPower;
    public double turretServoTargetRad = Double.NaN;        // SERVO 型砲台：伺服要去的角度；NaN = 沒有用（CR 型）
    public double turretServoRadPerSec = Math.toRadians(300.0);

    // 1-3 狀態
    public double tSec;
    public double x, y, headingRad;                  // 場地座標，朝向是連續值（不包角）
    public double vx, vy, omega;                     // 場地座標
    public final double[] wheelAngleRad = new double[4];     // 連續值
    public final double[] wheelTurnRate = new double[4];     // rad/s
    public final double[] wheelMps = new double[4];          // 輪緣速度

    public double flywheelRpm;
    public double flywheelMeasuredTicksPerSec;       // Hub 量到的轉速：每 50 ms 數幾格，所以一跳就是 20 格/s
    public double turretAngleRad, turretRateRadPerSec;

    // 1-4 量測（給檢查用）
    public double batteryVolts = 12.8, batteryAmps;
    public double accelMps2;                         // 目前加速度大小（1 kHz 濾波後約 20 ms）
    public double peakAccelMps2, minBatteryVolts = 99, peakAmps;
    public final double[] wheelSlipMps = new double[4];   // 每顆輪子跟地面的速度差（≤ 0.06 是正常的橡膠變形）
    public double slipMeters;                        // 四輪平均累積打滑距離
    public double tipSec;                            // 加速度超過「翹起來」門檻的累積時間

    // 1-5 內部
    private static final double kStepSec = 0.00025;  // 積分步長
    private static final double kSlipRefMps = 0.06;  // 滑動速度多大時摩擦力飽和
    private static final double kGravity = 9.81;
    static final double kRobotHalfMeters = 0.19;     // 車子一半的寬度，撞牆與畫面用（假設值）
    private static final double kWallStiffness = 20000;   // 單位 N/m：牆壁硬度
    private static final double kWallDamping = 800;       // 單位 N/(m/s)：撞牆不會彈回來
    private final double[] appliedTurnPower = new double[4];   // PWM 週期內真正輸出的功率
    private double appliedTurretPower;
    private double nextFrameSec = 0;
    private static final double kHubLoopSec = 0.010;            // 單位 s：Hub 多久算一次轉速控制（假設值）
    private final double[] flywheelTicks = new double[6];       // 最近 50 ms 的編碼器格數，舊的在前面
    private double flywheelPositionTicks, flywheelHubPower, nextHubSec;
    private double nextBallSec;
    // 單位 s：兩顆球隔多久。故意不固定，實際送球就是忽快忽慢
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

    /** 加速度超過這個值，車子可能會翹起來 (m/s²)；只看前後輪距與重心高度 */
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
                    servoBreakaway[i], servoFullPower, servoMaxRadPerSec, servoTauSec, dt);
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
            double net;   // 等效電壓比例：電流 = net × 堵轉電流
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
        double ax = (fx * cos - fy * sin + pushXNewtons + wallForce(x, vx)) / massKg;
        double ay = (fx * sin + fy * cos + pushYNewtons + wallForce(y, vy)) / massKg;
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

    /**
     * 連續旋轉伺服過了 dt 秒之後的轉速 (rad/s)
     * * 起動功率當成「摩擦」，不是死區：Axon 官方死區只有 2 µs（約 0.002 功率），推不動是齒輪和輪胎的阻力，
     * * 所以斷電時摩擦會幫忙煞住，不會一直滑。穩定轉速 = 最高轉速 × (功率 − 起動) / (全速 − 起動)
     */
    private static double servoRate(double rate, double power, double dead, double fullPower,
                                    double maxRadPerSec, double tauSec, double dt) {
        double full = Math.max(fullPower, dead + 0.05);   // 起動功率調得比全速功率還大時，避免除出負數
        double frictionRate = maxRadPerSec * dead / (full - dead);
        double pushRate = Math.max(-1.0, Math.min(1.0, power / full)) * (maxRadPerSec + frictionRate);
        double nextRate = rate + (pushRate - rate) * dt / tauSec;
        double frictionStep = frictionRate * dt / tauSec;
        return Math.abs(nextRate) <= frictionStep ? 0.0 : nextRate - Math.signum(nextRate) * frictionStep;
    }

    /** 牆壁的推力 (N)：車身陷進牆裡才有，只會往場內推 */
    private double wallForce(double position, double velocity) {
        if (fieldMeters <= 0.0) return 0.0;
        double low = kRobotHalfMeters - position;                    // > 0：碰到 0 那面牆
        double high = position - (fieldMeters - kRobotHalfMeters);   // > 0：碰到另一面牆
        if (low > 0) return Math.max(0.0, low * kWallStiffness - velocity * kWallDamping);
        if (high > 0) return Math.min(0.0, -high * kWallStiffness - velocity * kWallDamping);
        return 0.0;
    }

    // =====================================================================
    // 4. 內部計算：飛輪與砲台
    // =====================================================================

    /** 回傳飛輪馬達吃掉的電流 (A) */
    private double stepMechanisms(double dt, double voltRatio) {
        // 4-1 砲台
        turretRateRadPerSec = servoRate(turretRateRadPerSec, appliedTurretPower,
                turretBreakaway, turretFullPower, turretMaxRadPerSec, turretTauSec, dt);
        turretAngleRad += turretRateRadPerSec * dt;
        if (!Double.isNaN(turretServoTargetRad)) {
            double maxStepRad = turretServoRadPerSec * dt;
            turretAngleRad += Math.max(-maxStepRad, Math.min(maxStepRad, turretServoTargetRad - turretAngleRad));
        }
        if (turretAngleRad < turretMinRad || turretAngleRad > turretMaxRad) {
            turretAngleRad = Math.max(turretMinRad, Math.min(turretMaxRad, turretAngleRad));
            turretRateRadPerSec = 0.0;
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
        if (hubCoasts && power * emf > 0 && net * power < 0) net = 0.0;   // 跟驅動馬達一樣：同方向的小功率只滑行
        double nextRpm = flywheelRpm + net * flywheelFreeRpm * dt / flywheelTauSec;
        double friction = flywheelFrictionPower * flywheelFreeRpm * dt / flywheelTauSec;
        flywheelRpm = Math.abs(nextRpm) <= friction ? 0.0 : nextRpm - Math.signum(nextRpm) * friction;
        flywheelPositionTicks += flywheelRpm / 60.0 * flywheelTicksPerRev * dt;

        // 4-4 送球：送多久就一直有球；按一下（0.6 s）剛好一顆
        if (!feeding) {
            nextBallSec = tSec + 0.35;
        } else if (tSec >= nextBallSec) {
            nextBallSec = tSec + kBallGapSec[ballCount++ % kBallGapSec.length];
            flywheelRpm = Math.max(0.0, flywheelRpm - ballDropRpm);
        }
        return Math.max(0.0, net * power) * stallAmps;
    }
}
