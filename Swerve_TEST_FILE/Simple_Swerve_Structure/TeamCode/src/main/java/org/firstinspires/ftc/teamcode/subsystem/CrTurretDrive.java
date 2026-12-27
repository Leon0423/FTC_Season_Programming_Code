package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.PIDFController;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.CrRange;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;

/**
 * 砲台輸出（CR 型）：連續旋轉伺服 + 類比絕對編碼器，編碼器 PD + 目標速度前饋
 *
 * 由 Turret 建立與呼叫，不要自己 new；內部一律 rad，0 = 車頭正前方，逆時針為正
 *
 * * 有兩端極限時（kMinAngleDeg、kMaxAngleDeg）只在兩端之間轉，不會抄近路穿過轉不到的那一段
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 硬體與調參
 *   4. 角度讀取
 *   5. 輸出
 *   6. 卡住保護
 */
final class CrTurretDrive implements Turret.Drive {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 換算好的常數（deg → rad 只在這裡做一次）
    private static final double kDeadbandRad = Math.toRadians(TurretConstants.kDeadbandDeg);

    // 1-2 小參數（鎖死，不調）
    private static final double kMinRateRadPerSec = Math.toRadians(5.0);   // 目標動得比這慢就當作沒動，避免定位雜訊讓砲台抖
    private static final double kPowerWriteTolerance = 0.015;              // 變化比這小就不重送指令
    private static final double kLimitMarginRad = Math.toRadians(3.0);      // 目標離兩端至少留這麼多，才不會撞到底

    // 1-3 卡住保護（鎖死，不調）：大功率推 0.5 s、小功率推 2 s 還轉不到 2° → 停 1 s 再試，連續 3 次就停用
    // ! 小功率也要查：編碼器斷線時，誤差 25° 以內的功率都不到 0.5，伺服會一直轉到把線扯斷
    private static final double kStallMinPower = 0.5;
    private static final double kSlowStallMinPower = 0.05;
    private static final double kSlowStallSec = 2.0;
    private static final double kStallMoveRad = Math.toRadians(2.0);
    private static final double kStallSec = 0.5;
    private static final double kStallRestSec = 1.0;
    private static final int kStallMaxTries = 3;

    // 1-4 硬體（找不到的是 null）
    private final TurretConfig config;
    private final CrRange cr;            // null = 這座砲台還沒設定 CR 型
    private OpObject host;
    private CRServo servo;
    private AnalogInput encoder;
    private double writtenPower = 0.0;

    // 1-5 控制狀態
    private final PIDFController pid = new PIDFController(TurretConstants.kP, 0.0, TurretConstants.kD)
            .setOutputRange(-TurretConstants.kMaxPower, TurretConstants.kMaxPower);
    private double kF = TurretConstants.kF;     // 單位 power
    private double kV = TurretConstants.kV;     // 單位 power / (rad/s)
    private double offsetRad;                   // 朝正前方時編碼器的原始角度
    private double minRad, maxRad;              // 兩端極限
    private boolean limited;                    // false = 沒有極限，可以一直轉
    private long pidNanos;                      // 上一次算 PID 的時間
    private double stallAnchorRad;      // 上一次「有在動」或「沒在用力」的角度
    private long stallAnchorNanos;      // 上一次「有在動」或「沒在用力」的時間
    private long slowAnchorNanos;       // 同上，但小功率也算在用力
    private long restUntilNanos;        // 休息到什麼時候
    private boolean resting = false;
    private int stallCount = 0;
    private boolean slowStall = false;  // true = 最近一次是小功率推不動

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    CrTurretDrive(TurretConfig config) {
        this.config = config;
        cr = config.cr;
        if (cr != null) setRange(cr.offsetDeg, cr.minDeg, cr.maxDeg);
    }

    // =====================================================================
    // 3. 硬體與調參
    // =====================================================================

    @Override
    public void init(OpObject host) {
        // * 這裡只找硬體、不動作：INIT 時機器不能動
        this.host = host;
        writtenPower = 0.0;
        resetStall();
        if (cr == null) {
            host.reportHardwareWarning("Turret", config.name + "還沒設定 CR 型，見 TurretConstants 5-2");
            return;
        }
        servo = host.hardwareMap.tryGet(CRServo.class, config.servoName);
        encoder = host.hardwareMap.tryGet(AnalogInput.class, cr.encoderName);
        if (servo == null) warnMissing("連續旋轉伺服", config.servoName);
        else servo.setPower(0.0);
        if (encoder == null) warnMissing("類比編碼器", cr.encoderName);
    }

    private void warnMissing(String what, String name) {
        host.reportHardwareWarning("Turret", "找不到" + what + " \"" + name + "\"，已略過");
    }

    @Override
    public void start() {
        pid.reset();
    }

    @Override
    public void stop() {
        if (servo != null) servo.setPower(0.0);
        writtenPower = 0.0;
    }

    @Override
    public boolean isConnected() {
        return servo != null;
    }

    /** true = 伺服與編碼器都找得到（有 PID 可以調） */
    boolean canTune() {
        return servo != null && encoder != null;
    }

    /** 增益（單位見 TurretConstants 5-4） */
    void setGains(double kP, double kD, double kF, double kV) {
        pid.setCoefficients(kP, 0.0, kD, 0.0);
        this.kF = kF;
        this.kV = kV;
    }

    /** 零點與兩端極限（單位 deg，見 TurretConstants 5-3） */
    void setRange(double offsetDeg, double minDeg, double maxDeg) {
        offsetRad = Math.toRadians(offsetDeg);
        minRad = Math.toRadians(minDeg);
        maxRad = Math.toRadians(maxDeg);
        limited = maxDeg - minDeg < 360.0;
    }

    /** 忘記之前卡住幾次，重新開始算 */
    void resetStall() {
        stallCount = 0;
        resting = false;
        slowStall = false;
        stallAnchorNanos = slowAnchorNanos = SwerveModule.nanoClock.getAsLong();
    }

    /** 上次寫進伺服的功率，正 = 逆時針 */
    double getPower() {
        return cr == null ? 0.0 : writtenPower * cr.direction;
    }

    /** true = 用力推了還是不動，正在休息：卡住，或編碼器斷線 */
    boolean isBlocked() {
        return resting && !slowStall;
    }

    // =====================================================================
    // 4. 角度讀取
    // =====================================================================

    /** 編碼器的電壓 (V)；沒有編碼器時是 NaN */
    double getEncoderVolts() {
        return encoder == null ? Double.NaN : encoder.getVoltage();
    }

    /** 目前角度 (rad)；讀不到回傳 NaN。沒有極限時是 -π ~ π，有極限時以兩端的中間為準，可能超過 π */
    @Override
    public double angleRad() {
        return cr == null ? Double.NaN : toRange((readRawRad() - offsetRad) * cr.encoderDirection);
    }

    /** 編碼器的原始角度 (rad，0 ~ 2π)，還沒扣掉零點 */
    double readRawRad() {
        double fraction = (getEncoderVolts() - TurretConstants.kAnalogMinVolts)
                / (TurretConstants.kAnalogMaxVolts - TurretConstants.kAnalogMinVolts);
        return SwerveMath.clamp(fraction, 0.0, 1.0) * 2.0 * Math.PI;
    }

    /**
     * 同一個方向有很多種寫法（-170° = 190°）：換成離兩端中間最近的那一個
     * * 目前角度與目標都這樣換之後直接相減，就一定是從兩端之間走，不會穿過轉不到的那一段
     */
    private double toRange(double angleRad) {
        double middleRad = limited ? (minRad + maxRad) / 2.0 : 0.0;
        return middleRad + SwerveMath.angleWrapRad(angleRad - middleRad);
    }

    // =====================================================================
    // 5. 輸出：沒有極限走最短的方向，有極限只在兩端之間走
    // =====================================================================

    /** 直接給功率（正 = 逆時針），沒有卡住保護；只有調參用 */
    void runOpenLoop(double power) {
        if (servo != null) writePower(SwerveMath.clamp(power, -1.0, 1.0) * cr.direction);
    }

    @Override
    public void loop(boolean hasTarget, double targetRad, double targetRateRadPerSec) {
        if (servo == null) return;

        // 5-1 沒目標、讀不到角度、卡住休息中 → 不出力
        double currentRad = angleRad();
        double wantedRad = toRange(targetRad);
        double goalRad = limited ? SwerveMath.clamp(wantedRad, minRad + kLimitMarginRad, maxRad - kLimitMarginRad) : wantedRad;
        double errorRad = limited ? goalRad - currentRad : SwerveMath.angleWrapRad(goalRad - currentRad);
        if (!hasTarget || Double.isNaN(currentRad) || isStalled(currentRad, errorRad)) {
            pid.reset();
            writePower(0.0);
            return;
        }

        // 5-2 前饋：目標在動時直接給跟得上的功率，不必等誤差累積
        // * 目標在轉不到的地方：停在最近的一端等，不跟著它的速度推
        double power = goalRad == wantedRad && Math.abs(targetRateRadPerSec) > kMinRateRadPerSec
                ? kV * targetRateRadPerSec : 0.0;

        // 5-3 回授：死區外才修正
        // * 時間用 SwerveModule.nanoClock：電腦模擬時間跟真實時間不同，D 項才會算對
        long now = SwerveModule.nanoClock.getAsLong();
        double dtSeconds = (now - pidNanos) / 1e9;
        pidNanos = now;
        if (Math.abs(errorRad) <= kDeadbandRad) {
            pid.reset();
        } else {
            // * 目標固定給 0、現值給 -誤差：角度跨過 ±180° 時 D 項才不會暴衝
            power += pid.calculate(0.0, -errorRad, dtSeconds) + kF * Math.signum(errorRad);
        }
        writePower(SwerveMath.clamp(power * cr.direction,
                -TurretConstants.kMaxPower, TurretConstants.kMaxPower));
    }

    // =====================================================================
    // 6. 卡住保護
    // =====================================================================

    /**
     * 卡住或編碼器斷線的保護；true = 這一圈不要出力
     * ! 編碼器斷線讀到的是固定的 0 V，不檢查的話砲台會一直全速轉，把線扯斷
     */
    private boolean isStalled(double currentRad, double errorRad) {
        if (stallCount >= kStallMaxTries) {
            // * 只是離目標幾度、力氣太小推不動 → 目標換到遠處、要用大功率時再試一次
            if (!slowStall || pid.kP * Math.abs(errorRad) < kStallMinPower) return true;
            stallCount = kStallMaxTries - 1;
            slowStall = false;
        }
        long now = SwerveModule.nanoClock.getAsLong();
        if (resting) {
            if (now - restUntilNanos < 0) return true;
            resting = false;
            stallAnchorNanos = slowAnchorNanos = now;
        }
        // 6-1 有在動 → 之前的失敗次數不算；沒在用力 → 不計時
        boolean moved = Math.abs(SwerveMath.angleWrapRad(currentRad - stallAnchorRad)) >= kStallMoveRad;
        if (moved) stallCount = 0;
        if (moved || Math.abs(writtenPower) < kSlowStallMinPower) {
            stallAnchorRad = currentRad;
            stallAnchorNanos = slowAnchorNanos = now;
            return false;
        }
        if (Math.abs(writtenPower) < kStallMinPower) stallAnchorNanos = now;
        if ((now - stallAnchorNanos) / 1e9 < kStallSec && (now - slowAnchorNanos) / 1e9 < kSlowStallSec) return false;

        // 6-2 推了很久都沒動 → 休息
        slowStall = Math.abs(writtenPower) < kStallMinPower;
        stallCount++;
        resting = true;
        restUntilNanos = now + (long) (kStallRestSec * 1e9);
        if (stallCount >= kStallMaxTries) {
            host.reportHardwareWarning("Turret", "推不動，已停用：檢查 \""
                    + cr.encoderName + "\" 接線，或砲台是否卡住");
        }
        return true;
    }

    private void writePower(double power) {
        boolean stopNow = power == 0.0 && writtenPower != 0.0;
        if (!stopNow && Math.abs(power - writtenPower) <= kPowerWriteTolerance) return;
        servo.setPower(power);
        writtenPower = power;
    }
}
