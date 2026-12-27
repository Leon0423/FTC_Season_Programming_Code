package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.arch.utils.PIDFController;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;

/**
 * 砲台：支援位置型伺服（SERVO）與連續旋轉伺服 + 類比絕對編碼器（CR），在 TurretConstants.kType 選
 *
 * 用法：RegisterBehavior(turret) 之後呼叫 autoAim() 或 turnTo...()；預設 OFF，不會自己轉
 *
 * 角度：0 = 車頭正前方，逆時針為正；給人用的方法是 deg，內部一律 rad
 *
 * * CR 型有兩端極限時（kMinAngleDeg、kMaxAngleDeg）只在兩端之間轉，不會抄近路穿過轉不到的那一段
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 命令
 *   4. 角度讀取與到位判斷
 *   5. 生命週期
 *   6. 目標角度
 *   7. CR 型輸出
 *   8. SERVO 型輸出
 */
public class Turret extends OpBehavior {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private enum Mode {
        OFF, AUTO_AIM, ROBOT_ANGLE, FIELD_ANGLE, OPEN_LOOP
    }

    // 1-1 換算好的常數（deg → rad 只在這裡做一次）
    private static final double kDeadbandRad = Math.toRadians(TurretConstants.kDeadbandDeg);
    private static final double kReadyToleranceRad = Math.toRadians(TurretConstants.kReadyToleranceDeg);
    // 砲台每轉 1 rad，伺服 position 變多少
    private static final double kPositionPerRad = TurretConstants.kDirection * TurretConstants.kGearRatio
            / Math.toRadians(TurretConstants.kServoRangeDeg);

    // 1-2 小參數（鎖死，不調）
    private static final double kMinRateRadPerSec = Math.toRadians(5.0);   // 目標動得比這慢就當作沒動，避免定位雜訊讓砲台抖
    private static final double kPowerWriteTolerance = 0.015;              // 變化比這小就不重送指令
    private static final double kPositionWriteTolerance = 0.0015;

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

    // 1-4 目標
    private final AimTarget aim;
    private Mode mode = Mode.OFF;
    private double manualRad = 0.0;             // ROBOT_ANGLE、FIELD_ANGLE 的角度
    private double manualRateRadPerSec = 0.0;   // ROBOT_ANGLE 的目標自己在動的速度
    private double openLoopPower = 0.0;         // OPEN_LOOP 的功率，正 = 逆時針
    private double targetRad = 0.0;             // 這一圈的目標（相對車頭）
    private double targetRateRadPerSec = 0.0;   // 目標自己在動的速度

    // 1-5 硬體（沒用到或找不到的是 null）
    private CRServo crServo;
    private AnalogInput encoder;
    private Servo servo;
    private double writtenPower = 0.0;
    private double writtenPosition = Double.NaN;   // NaN = 還沒寫過

    // 1-6 CR 型的控制狀態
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

    /** @param aim 瞄準角度與車頭方向從這裡來；只用 turnToRobotAngle() 的話可以傳 null */
    public Turret(AimTarget aim) {
        this.aim = aim;
        setRange(TurretConstants.kEncoderOffsetDeg, TurretConstants.kMinAngleDeg, TurretConstants.kMaxAngleDeg);
    }

    // =====================================================================
    // 3. 命令
    // =====================================================================

    /** 自動瞄準 AimTarget 的目標；還沒有瞄準結果時不會動 */
    public void autoAim() {
        mode = Mode.AUTO_AIM;
    }

    /** 轉到相對車頭的角度 (deg，正前方 0，逆時針為正) */
    public void turnToRobotAngle(double angleDeg) {
        turnToRobotAngle(angleDeg, 0.0);
    }

    /** 同上，但目標自己一直在動（deg/s，逆時針為正）：用速度前饋跟上；每圈都要給新的角度 */
    public void turnToRobotAngle(double angleDeg, double rateDegPerSec) {
        mode = Mode.ROBOT_ANGLE;
        manualRad = Math.toRadians(angleDeg);
        manualRateRadPerSec = Math.toRadians(rateDegPerSec);
    }

    /** 一直指向場地的某個方向 (deg)，車子轉時會自動抵銷；需要 AimTarget */
    public void turnToFieldAngle(double angleDeg) {
        mode = Mode.FIELD_ANGLE;
        manualRad = Math.toRadians(angleDeg);
    }

    /** 停止出力（SERVO 型會停在最後的位置） */
    public void turnOff() {
        mode = Mode.OFF;
    }

    /** CR 型直接給功率（正 = 逆時針），沒有卡住保護；只有調參用 */
    public void runOpenLoop(double power) {
        mode = Mode.OPEN_LOOP;
        openLoopPower = power;
    }

    /** 換 CR 型的增益（單位見 TurretConstants 5-4）；只有調參用，比賽用 TurretConstants 的值 */
    public void setGains(double kP, double kD, double kF, double kV) {
        pid.setCoefficients(kP, 0.0, kD, 0.0);
        this.kF = kF;
        this.kV = kV;
    }

    /** 換 CR 型的零點與兩端極限（單位 deg，見 TurretConstants 5-3）；只有調參用 */
    public void setRange(double offsetDeg, double minDeg, double maxDeg) {
        offsetRad = Math.toRadians(offsetDeg);
        minRad = Math.toRadians(minDeg);
        maxRad = Math.toRadians(maxDeg);
        limited = maxDeg - minDeg < 360.0;
    }

    /** 忘記之前卡住幾次，重新開始算 */
    public void resetStall() {
        stallCount = 0;
        resting = false;
        slowStall = false;
        stallAnchorNanos = slowAnchorNanos = SwerveModule.nanoClock.getAsLong();
    }

    // =====================================================================
    // 4. 角度讀取與到位判斷
    // =====================================================================

    /** true = CR 型，而且伺服與編碼器都找得到（有 PID 可以調） */
    public boolean canTune() {
        return crServo != null && encoder != null;
    }

    /** 上次寫進伺服的功率，正 = 逆時針 */
    public double getPower() {
        return writtenPower * TurretConstants.kDirection;
    }

    /** true = 用力推了還是不動，正在休息：卡住，或編碼器斷線 */
    public boolean isBlocked() {
        return resting && !slowStall;
    }

    /** 編碼器的電壓 (V)；沒有編碼器時是 NaN */
    public double getEncoderVolts() {
        return encoder == null ? Double.NaN : encoder.getVoltage();
    }

    /** 編碼器的原始角度 (deg，0 ~ 360)，還沒扣掉零點；沒有編碼器時是 NaN */
    public double getRawDeg() {
        return Math.toDegrees(readRawRad());
    }

    /**
     * 目前角度 (deg)；讀不到時是 NaN。沒有極限時是 -180 ~ 180，有極限時以兩端的中間為準，可能超過 180
     * ! SERVO 型沒有編碼器，回傳的是下達的位置
     */
    public double getAngleDeg() {
        return Math.toDegrees(readAngleRad());
    }

    /** 目標角度 (deg，-180 ~ 180) */
    public double getTargetDeg() {
        return Math.toDegrees(targetRad);
    }

    /**
     * true = 已經轉到目標（誤差在 kReadyToleranceDeg 以內）；沒下命令、沒有瞄準結果時是 false
     * ! SERVO 型沒有編碼器，命令一送出就會是 true，射球前要自己多等一下
     * ! 可能一直到不了（卡住、超出範圍），等待時一定要加逾時；找不到伺服時固定回傳 true，不會讓自動卡住
     */
    public boolean isAtTarget() {
        if (crServo == null && servo == null) return true;
        // * 誤差是 NaN（讀不到角度）時，比較結果就是 false
        return updateTarget() && Math.abs(SwerveMath.angleWrapRad(targetRad - readAngleRad())) <= kReadyToleranceRad;
    }

    /** 目前角度 (rad)；讀不到回傳 NaN */
    private double readAngleRad() {
        if (TurretConstants.kType == TurretConstants.Type.SERVO) {
            return SwerveMath.angleWrapRad((writtenPosition - TurretConstants.kCenterPosition) / kPositionPerRad);
        }
        return toRange((readRawRad() - offsetRad) * TurretConstants.kEncoderDirection);
    }

    private double readRawRad() {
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
    // 5. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        // * 同一個物件可能重複使用，上一場的狀態要清掉
        writtenPower = 0.0;
        writtenPosition = Double.NaN;
        resetStall();
        if (aim != null && !aim.isRegistered()) {
            m_object.reportHardwareWarning("Turret", "AimTarget 沒有掛上，要先 RegisterBehavior(aim)");
        }
        // * 這裡只找硬體、不動作：INIT 時機器不能動
        if (TurretConstants.kType == TurretConstants.Type.SERVO) {
            servo = m_object.hardwareMap.tryGet(Servo.class, TurretConstants.kServoName);
            if (servo == null) warnMissing("伺服", TurretConstants.kServoName);
            return;
        }
        crServo = m_object.hardwareMap.tryGet(CRServo.class, TurretConstants.kServoName);
        encoder = m_object.hardwareMap.tryGet(AnalogInput.class, TurretConstants.kEncoderName);
        if (crServo == null) warnMissing("連續旋轉伺服", TurretConstants.kServoName);
        else crServo.setPower(0.0);
        if (encoder == null) warnMissing("類比編碼器", TurretConstants.kEncoderName);
    }

    @Override
    public void Start() {
        pid.reset();
    }

    @Override
    public void Loop() {
        boolean hasTarget = updateTarget();
        if (crServo != null) loopCr(hasTarget);
        if (servo != null && hasTarget) writePosition(resolvePosition(targetRad));

        if (Debug.isLogCycle() && mode != Mode.OFF) {
            Debug.Log(hasTarget ? String.format("砲台 %.0f° / %.0f°", getAngleDeg(), getTargetDeg())
                    : "! 砲台沒有目標：檢查 AimConstants 的目標座標與 Pinpoint");
        }
    }

    @Override
    public void Stop() {
        mode = Mode.OFF;
        if (crServo != null) crServo.setPower(0.0);
        writtenPower = 0.0;
    }

    private void warnMissing(String what, String name) {
        m_object.reportHardwareWarning("Turret", "找不到" + what + " \"" + name + "\"，已略過");
    }

    // =====================================================================
    // 6. 目標角度
    // =====================================================================

    /** 更新 targetRad 與 targetRateRadPerSec；回傳 false = 現在沒有目標，不要出力 */
    private boolean updateTarget() {
        targetRateRadPerSec = 0.0;
        switch (mode) {
            case ROBOT_ANGLE:
                targetRad = SwerveMath.angleWrapRad(manualRad);
                targetRateRadPerSec = manualRateRadPerSec;
                return true;
            case FIELD_ANGLE:
                if (aim == null || !aim.hasHeading()) return false;
                targetRad = SwerveMath.angleWrapRad(manualRad - aim.getRobotHeadingRad());
                targetRateRadPerSec = -aim.getRobotOmegaRadPerSec();
                return true;
            case AUTO_AIM:
                if (aim == null || !aim.hasSolution()) return false;
                targetRad = aim.getTurretRad();
                targetRateRadPerSec = aim.getTurretRateRadPerSec();
                return true;
            default:
                return false;
        }
    }

    // =====================================================================
    // 7. CR 型輸出：編碼器 PD + 目標速度前饋；沒有極限走最短的方向，有極限只在兩端之間走
    // =====================================================================

    private void loopCr(boolean hasTarget) {
        if (mode == Mode.OPEN_LOOP) {
            writePower(SwerveMath.clamp(openLoopPower, -1.0, 1.0) * TurretConstants.kDirection);
            return;
        }

        // 7-1 沒目標、讀不到角度、卡住休息中 → 不出力
        double currentRad = readAngleRad();
        double wantedRad = toRange(targetRad);
        double goalRad = limited ? SwerveMath.clamp(wantedRad, minRad + kLimitMarginRad, maxRad - kLimitMarginRad) : wantedRad;
        double errorRad = limited ? goalRad - currentRad : SwerveMath.angleWrapRad(goalRad - currentRad);
        if (!hasTarget || Double.isNaN(currentRad) || isStalled(currentRad, errorRad)) {
            pid.reset();
            writePower(0.0);
            return;
        }

        // 7-2 前饋：目標在動時直接給跟得上的功率，不必等誤差累積
        // * 目標在轉不到的地方：停在最近的一端等，不跟著它的速度推
        double power = goalRad == wantedRad && Math.abs(targetRateRadPerSec) > kMinRateRadPerSec
                ? kV * targetRateRadPerSec : 0.0;

        // 7-3 回授：死區外才修正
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
        writePower(SwerveMath.clamp(power * TurretConstants.kDirection,
                -TurretConstants.kMaxPower, TurretConstants.kMaxPower));
    }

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
        // 7-4 有在動 → 之前的失敗次數不算；沒在用力 → 不計時
        boolean moved = Math.abs(SwerveMath.angleWrapRad(currentRad - stallAnchorRad)) >= kStallMoveRad;
        if (moved) stallCount = 0;
        if (moved || Math.abs(writtenPower) < kSlowStallMinPower) {
            stallAnchorRad = currentRad;
            stallAnchorNanos = slowAnchorNanos = now;
            return false;
        }
        if (Math.abs(writtenPower) < kStallMinPower) stallAnchorNanos = now;
        if ((now - stallAnchorNanos) / 1e9 < kStallSec && (now - slowAnchorNanos) / 1e9 < kSlowStallSec) return false;

        // 7-5 推了很久都沒動 → 休息
        slowStall = Math.abs(writtenPower) < kStallMinPower;
        stallCount++;
        resting = true;
        restUntilNanos = now + (long) (kStallRestSec * 1e9);
        if (stallCount >= kStallMaxTries) {
            m_object.reportHardwareWarning("Turret", "推不動，已停用：檢查 \""
                    + TurretConstants.kEncoderName + "\" 接線，或砲台是否卡住");
        }
        return true;
    }

    private void writePower(double power) {
        boolean stopNow = power == 0.0 && writtenPower != 0.0;
        if (!stopNow && Math.abs(power - writtenPower) <= kPowerWriteTolerance) return;
        crServo.setPower(power);
        writtenPower = power;
    }

    // =====================================================================
    // 8. SERVO 型輸出
    // =====================================================================

    /**
     * 角度 → position：同一個角度多轉一圈、少轉一圈也算到
     *   有多個可以用 → 選離目前位置最近的，才不會在邊界來回跳
     *   都超出範圍   → 停在最接近的極限
     */
    private double resolvePosition(double angleRad) {
        double nowPosition = Double.isNaN(writtenPosition) ? TurretConstants.kCenterPosition : writtenPosition;
        double best = nowPosition;
        double bestCost = Double.POSITIVE_INFINITY;
        for (int turn = -1; turn <= 1; turn++) {
            double position = TurretConstants.kCenterPosition + (angleRad + turn * 2.0 * Math.PI) * kPositionPerRad;
            double clipped = SwerveMath.clamp(position, TurretConstants.kMinPosition, TurretConstants.kMaxPosition);
            // * 超出範圍的加 1000，只有全部都超出時才會被選到
            double cost = position == clipped ? Math.abs(position - nowPosition) : 1000.0 + Math.abs(position - clipped);
            if (cost < bestCost) {
                bestCost = cost;
                best = clipped;
            }
        }
        return best;
    }

    private void writePosition(double position) {
        // * NaN（還沒寫過）比較結果是 false，所以第一次一定會寫
        if (Math.abs(position - writtenPosition) <= kPositionWriteTolerance) return;
        servo.setPosition(position);
        writtenPosition = position;
    }
}
