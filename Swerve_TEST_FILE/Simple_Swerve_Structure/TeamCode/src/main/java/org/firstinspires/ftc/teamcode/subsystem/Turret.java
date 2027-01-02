package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.arch.utils.PIDFController;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;

import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** 一座砲台：支援位置型伺服（SERVO）與連續旋轉伺服 + 類比絕對編碼器（CR），看設定（TurretConfig）是哪一種 */
public class Turret extends OpBehavior {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private enum Mode {
        OFF, AUTO_AIM, ROBOT_ANGLE, FIELD_ANGLE, OPEN_LOOP, POSITION
    }

    // 1-1 換算好的常數（deg → rad 只在這裡做一次）
    private static final double kUnmeasuredEndRad = Math.toRadians(170.0);   // 還沒量兩端時，從開機位置最多轉這麼遠

    // 1-2 小參數（鎖死，不調）
    private static final double kMinRateRadPerSec = Math.toRadians(5.0);
    private static final double kPowerWriteTolerance = 0.015;              // 變化比這小就不重送指令
    // ! 不可以太大：差比這小就不送，砲台會停在偏左或偏右的地方（0.0005 約 0.2°，0.0015 約 0.6°）
    private static final double kPositionWriteTolerance = 0.0005;

    private static final double kLimitMarginRad = Math.toRadians(3.0);

    private static final double kMeasurePositionPerSec = 0.1;              // 量伺服時慢慢轉，才來得及停

    // 一圈之內角度變超過這麼多 = 編碼器線鬆了，不是真的轉
    private static final double kJumpRad = Math.toRadians(60.0);
    private static final double kMaxRateRadPerSec = Math.toRadians(800.0);
    private static final double kLostSec = 0.3;                            // 這麼久都讀不到才警告
    private static final double kOverTurnRad = Math.toRadians(30.0);        // 超出兩端這麼多就不出力
    private static final double kSwitchEndRad = Math.toRadians(10.0);       // 目標在轉不到的地方時，避免兩端來回跳

    // 1-3 卡住保護（鎖死，不調）：功率 × 時間累計到這麼多還轉不到 2° → 停 1 s 再試一次，還是不動就停用
    // ! 小功率也要算：編碼器斷線時角度不會變，伺服會一直轉到把線扯斷
    private static final double kStallPowerSec = 0.2;                      // 全功率 0.2 s、功率 0.1 時 2 s
    private static final double kStallMinPower = 0.05;
    private static final double kStallMoveRad = Math.toRadians(2.0);
    private static final double kStallRestSec = 1.0;
    private static final int kStallMaxTries = 2;
    private static final double kStallMorePower = 0.06;                    // 停用後，要用的力比上次多這麼多才再試
    private static final double kStallTopPower = 0.5;                      // 這麼大力還推不動就不再試

    // 1-4 設定與目標
    private final TurretConfig config;
    private final boolean isServo;              // true = SERVO 型
    private double positionPerRad;
    private final AimTarget aim;
    private final AimTarget.TurretAim target;   // 這一座的瞄準結果
    private Mode mode = Mode.OFF;
    private double manualRad = 0.0;
    private double manualRateRadPerSec = 0.0;
    private double openLoopPower = 0.0;
    private double targetRad = 0.0;             // 這一圈的目標（相對車頭）
    private double targetRateRadPerSec = 0.0;   // 目標自己在動的速度
    private double trimRad;                     // 目標角度修正，逆時針（往左）為正
    private double missRad = 0.0;               // 目標在轉不到的地方時，還差多少

    // 1-5 硬體
    private CRServo crServo;
    private AnalogInput encoder;
    private Servo servo;
    private double writtenPower = 0.0;
    private double writtenPosition = Double.NaN;   // NaN = 還沒寫過

    private double centerPosition;                 // SERVO 型：朝正前方時的 position
    private double leadSec = TurretConstants.kServoLeadSec;
    private double minPosition = TurretConstants.kMinPosition, maxPosition = TurretConstants.kMaxPosition;
    private double wantedPosition;                 // 量伺服時要轉到的 position
    private double estimatedPosition = Double.NaN; // 沒有編碼器，用轉速估計伺服真的轉到哪裡
    private long estimateNanos;

    // 1-6 CR 型的控制狀態
    private final PIDFController pid = new PIDFController(TurretConstants.kP, 0.0, TurretConstants.kD)
            .setOutputRange(-TurretConstants.kMaxPower, TurretConstants.kMaxPower);
    private double kF = TurretConstants.kF;     // 單位 power
    private double kV = TurretConstants.kV;     // 單位 power / (rad/s)
    private double deadbandRad = Math.toRadians(TurretConstants.kDeadbandDeg);
    private double maxPower = TurretConstants.kMaxPower;
    private double offsetRad;                   // 朝正前方時編碼器的原始角度
    private double minRad, maxRad;              // 兩端極限
    private boolean measured;                   // false = 還沒量兩端
    private boolean multiTurn;                  // true = 兩端相差超過一圈，同一個方向有好幾個角度可以選
    private double goalRad = Double.NaN;        // 這次要轉到哪裡（累計角度），NaN = 從現在的位置重新選
    private boolean exactTurn = false;          // true = 目標就是累計角度，不換成最近的那一圈
    // ! 編碼器只知道一圈內的角度：換程式（自動 → 手動）時要記得線已經繞了幾圈；Control Hub 重開就會忘記
    private static final Map<String, Double> savedAngleRad = new HashMap<>();   // 伺服名稱 → 累計角度
    private double angleRad = Double.NaN;       // 連續累計的角度，轉過 180° 不會跳成 -180°
    private long angleNanos;
    private boolean encoderLost = false;        // true = 角度突然跳掉
    private double lostSec = 0.0;
    private long loopNanos;                     // 上一圈的時間
    private double stallAnchorRad;
    private double stallPowerSec = 0.0;         // 角度沒變的這段時間，功率 × 時間
    private long restUntilNanos;                // 休息到什麼時候
    private boolean resting = false;
    private int stallCount = 0;
    private double stalledPower = 0.0;          // 最近一次推不動時用的力

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public Turret(AimTarget aim, TurretConfig config) {
        this.aim = aim;
        this.config = config;
        target = aim == null ? null : aim.addTurret(config);
        isServo = config.type == TurretConstants.Type.SERVO;
        centerPosition = config.centerPosition;
        setServoRange(TurretConstants.kServoRangeDeg);
        setAngleTrim(aim == null ? 0.0 : TurretConstants.kAngleTrimDeg);   // 量零點、調 PID 時不修正
        setRange(config.encoderOffsetDeg, config.minAngleDeg, config.maxAngleDeg);
    }

    /** 建立這台車的砲台：pair = true 是 A、B 兩座，false 只有一座 */
    public static List<Turret> createAll(AimTarget aim, boolean pair) {
        if (!pair) return Collections.singletonList(new Turret(aim, TurretConstants.kMain));
        Turret a = new Turret(aim, TurretConstants.kPairA), b = new Turret(aim, TurretConstants.kPairB);
        a.setAngleTrim(TurretConstants.kPairAAngleTrimDeg);
        b.setAngleTrim(TurretConstants.kSecondAngleTrimDeg);
        return Arrays.asList(a, b);
    }

    // =====================================================================
    // 3. 命令
    // =====================================================================

    /** 自動瞄準 AimTarget 的目標 */
    public void autoAim() {
        mode = Mode.AUTO_AIM;
    }

    /** 轉到相對車頭的角度 (deg，正前方 0，逆時針為正) */
    public void turnToRobotAngle(double angleDeg) {
        turnToRobotAngle(angleDeg, 0.0);
    }

    /** 同上，但目標自己一直在動（deg/s，逆時針為正）：用速度前饋跟上 */
    public void turnToRobotAngle(double angleDeg, double rateDegPerSec) {
        mode = Mode.ROBOT_ANGLE;
        exactTurn = false;
        manualRad = Math.toRadians(angleDeg);
        manualRateRadPerSec = Math.toRadians(rateDegPerSec);
    }

    /** 調參用：CR 型轉到累計角度 (deg)，360 和 0 是不同的位置 */
    public void turnToTotalAngle(double angleDeg, double rateDegPerSec) {
        turnToRobotAngle(angleDeg, rateDegPerSec);
        exactTurn = !isServo;
    }

    /** 一直指向場地的某個方向 (deg)，車子轉時會自動抵銷 */
    public void turnToFieldAngle(double angleDeg) {
        mode = Mode.FIELD_ANGLE;
        manualRad = Math.toRadians(angleDeg);
    }

    /** 停止出力 */
    public void turnOff() {
        mode = Mode.OFF;
    }

    /** CR 型直接給功率（正 = 逆時針），沒有卡住保護 */
    public void runOpenLoop(double power) {
        mode = Mode.OPEN_LOOP;
        openLoopPower = power;
    }

    /** 換 SERVO 型的正前方 position (0 ~ 1) 與提前量 (s) */
    public void setServo(double centerPosition, double leadSec) {
        this.centerPosition = centerPosition;
        this.leadSec = leadSec;
    }

    /** 換 SERVO 型 position 0 → 1 時伺服轉多少 (deg) */
    public void setServoRange(double rangeDeg) {
        positionPerRad = config.direction * TurretConstants.kGearRatio / Math.toRadians(rangeDeg);
    }

    /** 換目標角度修正 (deg)：正 = 往左多轉，負 = 往右多轉 */
    public void setAngleTrim(double trimDeg) {
        trimRad = Math.toRadians(trimDeg);
    }

    /** 換 SERVO 型的兩端 position (0 ~ 1) */
    public void setServoEnds(double minPosition, double maxPosition) {
        this.minPosition = Math.min(minPosition, maxPosition);
        this.maxPosition = Math.max(minPosition, maxPosition);
    }

    /**
     * 量伺服用：SERVO 型慢慢轉到這個 position (0 ~ 1)
     * ! 不受兩端限制；開機後第一次不知道伺服在哪裡，會直接跳過去
     */
    public void runToPosition(double position) {
        mode = Mode.POSITION;
        wantedPosition = SwerveMath.clamp(position, 0.0, 1.0);
    }

    /** 最近一次送給伺服的 position (0 ~ 1)，還沒送過是 NaN */
    public double getPosition() {
        return writtenPosition;
    }

    /** 換 CR 型的增益（單位見 TurretConstants 6-4） */
    public void setGains(double kP, double kD, double kF, double kV) {
        pid.setCoefficients(kP, 0.0, kD, 0.0);
        this.kF = kF;
        this.kV = kV;
    }

    /** 換 CR 型的死區 (deg) 與最大功率 (0 ~ 1) */
    public void setLimits(double deadbandDeg, double maxPower) {
        deadbandRad = Math.toRadians(deadbandDeg);
        this.maxPower = maxPower;
        pid.setOutputRange(-maxPower, maxPower);
    }

    /** 換 CR 型的零點與兩端極限（剛好相差 360 = 還沒量；超過 360 = 可以轉好幾圈） */
    public void setRange(double offsetDeg, double minDeg, double maxDeg) {
        double movedRad = SwerveMath.angleWrapRad(Math.toRadians(offsetDeg) - offsetRad);
        offsetRad = Math.toRadians(offsetDeg);
        minRad = Math.toRadians(minDeg);
        maxRad = Math.toRadians(maxDeg);
        measured = maxDeg - minDeg != 360.0;
        multiTurn = maxDeg - minDeg > 360.0;
        goalRad = Double.NaN;
        // ! 可以轉好幾圈時不能重新讀：會忘記已經轉了幾圈
        if (multiTurn) angleRad -= movedRad * config.encoderDirection / TurretConstants.kEncoderGearRatio;
        else angleRad = Double.NaN;
    }

    /** 現在的位置就是線沒有繞的那一圈 */
    public void resetTurns() {
        savedAngleRad.remove(config.servoName);
        angleRad = goalRad = Double.NaN;
    }

    /** 忘記每座砲台轉了幾圈：下次 INIT 當作在正前方那一圈 */
    public static void forgetTurns() {
        savedAngleRad.clear();
    }

    /** 忘記之前卡住幾次，重新開始算 */
    public void resetStall() {
        stallCount = 0;
        resting = false;
        stallPowerSec = 0.0;
    }

    // =====================================================================
    // 4. 角度讀取與到位判斷
    // =====================================================================

    /** true = CR 型，而且伺服與編碼器都找得到（有 PID 可以調） */
    public boolean canTune() {
        return crServo != null && encoder != null;
    }

    public double getPower() {
        return writtenPower * config.direction;
    }

    /** true = 用力推了還是不動，正在休息：卡住，或編碼器斷線 */
    public boolean isBlocked() {
        return encoderLost || resting && isHardStall();
    }

    /** true = 角度突然跳掉：編碼器線鬆了 */
    public boolean isEncoderLost() {
        return encoderLost;
    }

    /** 編碼器的電壓 (V) */
    public double getEncoderVolts() {
        return encoder == null ? Double.NaN : encoder.getVoltage();
    }

    /** 編碼器的原始角度 (deg，0 ~ 360)，還沒扣掉零點 */
    public double getRawDeg() {
        return Math.toDegrees(readRawRad());
    }

    /**
     * 目前角度 (deg)
     * ! SERVO 型沒有編碼器，回傳的是下達的位置；還沒下過命令、或找不到伺服時是 NaN
     */
    public double getAngleDeg() {
        double angleRad = readAngleRad() - trimRad;
        return Math.toDegrees(isServo ? SwerveMath.angleWrapRad(angleRad) : angleRad);
    }

    /** 目標角度修正 (deg)，往左為正 */
    public double getAngleTrimDeg() {
        return Math.toDegrees(trimRad);
    }

    /** 目標在轉不到的地方時，車頭要轉幾度才瞄得到 (deg，逆時針為正)；轉得到 = 0 */
    public double getMissDeg() {
        return Math.toDegrees(missRad);
    }

    public AimTarget.TurretAim getTarget() {
        return target;
    }

    AimTarget getAim() {
        return aim;
    }

    public TurretConfig getConfig() {
        return config;
    }

    /** true = 自動瞄準中，而且有瞄準結果 */
    public boolean isAiming() {
        return mode == Mode.AUTO_AIM && aim != null && aim.hasSolution();
    }

    /** 目標角度 (deg，-180 ~ 180) */
    public double getTargetDeg() {
        return Math.toDegrees(targetRad);
    }

    /**
     * true = 離目標 toleranceDeg 以內（至少 0.5°）
     * ! SERVO 型沒有編碼器，是用 kServoSpeedDegPerSec 估計的：被卡住、被推歪都看不出來
     * ! 可能一直到不了（卡住、超出範圍），等待時一定要加逾時；找不到伺服、編碼器時固定回傳 true，不會讓自動卡住
     */
    public boolean isAtTarget(double toleranceDeg) {
        if (crServo == null && servo == null) return true;
        if (!updateTarget()) return false;
        double currentRad = isServo ? estimateAngleRad() : readAngleRad();
        if (crServo != null && Double.isNaN(currentRad)) return true;
        double toleranceRad = Math.toRadians(Math.max(0.5, Math.abs(toleranceDeg)));
        if (Math.abs(SwerveMath.angleWrapRad(targetRad + trimRad - currentRad)) > toleranceRad) return false;
        // * 要退一圈時方向一開始就是對的，但馬上要轉走，不算到了
        return isServo || Math.abs(resolveGoal(targetRad + trimRad, currentRad) - currentRad) <= toleranceRad;
    }

    /** SERVO 型：估計真的轉到哪裡 (rad)，還沒送過命令是 NaN */
    private double estimateAngleRad() {
        long now = SwerveModule.nanoClock.getAsLong();
        double stepMax = Math.toRadians(TurretConstants.kServoSpeedDegPerSec) * Math.abs(positionPerRad) * Math.max(0.0, (now - estimateNanos) / 1e9);
        estimateNanos = now;
        estimatedPosition += SwerveMath.clamp(writtenPosition - estimatedPosition, -stepMax, stepMax);
        return (estimatedPosition - centerPosition) / positionPerRad;
    }

    /** 目前角度 (rad)，還沒扣掉 trimRad */
    private double readAngleRad() {
        if (isServo) return SwerveMath.angleWrapRad((writtenPosition - centerPosition) / positionPerRad);
        // ! 編碼器轉的圈數跟砲台不一樣，先用編碼器的角度算，最後才除以齒輪比
        double ratio = TurretConstants.kEncoderGearRatio;
        double encoderRad = SwerveMath.angleWrapRad((readRawRad() - offsetRad) * config.encoderDirection);
        long now = SwerveModule.nanoClock.getAsLong();
        double dtSeconds = (now - angleNanos) / 1e9;
        angleNanos = now;
        if (Double.isNaN(angleRad)) {
            if (!measured) {
                minRad = encoderRad / ratio - kUnmeasuredEndRad;
                maxRad = encoderRad / ratio + kUnmeasuredEndRad;
            }
            encoderLost = false;
            double nearRad = (minRad + maxRad) / 2.0 * ratio;
            if (multiTurn) {
                Double saved = savedAngleRad.get(config.servoName);
                nearRad = saved == null ? 0.0 : saved * ratio;
            }
            angleRad = (nearRad + SwerveMath.angleWrapRad(encoderRad - nearRad)) / ratio;
            return angleRad;
        }
        double movedRad = SwerveMath.angleWrapRad(encoderRad - angleRad * ratio) / ratio;
        encoderLost = Math.abs(movedRad) > kJumpRad + kMaxRateRadPerSec * dtSeconds;
        if (!encoderLost) angleRad += movedRad;
        if (multiTurn && !encoderLost && lostSec < kLostSec) savedAngleRad.put(config.servoName, angleRad);
        return angleRad;
    }

    private double readRawRad() {
        double fraction = (getEncoderVolts() - TurretConstants.kAnalogMinVolts)
                / (TurretConstants.kAnalogMaxVolts - TurretConstants.kAnalogMinVolts);
        return SwerveMath.clamp(fraction, 0.0, 1.0) * 2.0 * Math.PI;
    }

    /** 同一個方向有很多種寫法（-170° = 190°）：換成離兩端中間最近的那一個 */
    private double toRange(double angleRad) {
        double middleRad = (minRad + maxRad) / 2.0;
        return middleRad + SwerveMath.angleWrapRad(angleRad - middleRad);
    }

    // =====================================================================
    // 5. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        writtenPower = 0.0;
        writtenPosition = estimatedPosition = Double.NaN;
        missRad = 0.0;
        angleRad = goalRad = Double.NaN;
        lostSec = 0.0;
        resetStall();
        if (aim != null && !aim.isRegistered()) {
            m_object.reportHardwareWarning("Turret", "AimTarget 沒有掛上，要先 RegisterBehavior(aim)");
        }
        if (TurretConstants.kCount == 0) return;   // 這台沒有砲台：兩個伺服都是 null，什麼都不做
        if (isServo) {
            servo = m_object.hardwareMap.tryGet(Servo.class, config.servoName);
            if (servo == null) warnMissing("位置型伺服", config.servoName);
            return;
        }
        crServo = m_object.hardwareMap.tryGet(CRServo.class, config.servoName);
        encoder = m_object.hardwareMap.tryGet(AnalogInput.class, config.encoderName);
        if (crServo == null) warnMissing("連續旋轉伺服", config.servoName);
        else crServo.setPower(0.0);
        if (encoder == null) warnMissing("類比編碼器", config.encoderName);
        else readAngleRad();     // 還沒量兩端時，從這個位置算最多能轉多遠
    }

    @Override
    public void Start() {
        pid.reset();
    }

    @Override
    public void Loop() {
        boolean hasTarget = updateTarget();
        missRad = 0.0;
        if (crServo != null) loopCr(hasTarget);
        if (servo != null && mode == Mode.POSITION) stepToPosition();
        else if (servo != null && hasTarget) {
            double position = resolvePosition(targetRad + trimRad);
            missRad = SwerveMath.angleWrapRad(targetRad + trimRad - (position - centerPosition) / positionPerRad);
            if (Math.abs(missRad) < 1e-6) missRad = 0.0;
            writePosition(position);
        }

        if (Debug.isLogCycle() && mode != Mode.OFF && mode != Mode.POSITION) {
            Debug.Log(hasTarget ? String.format("砲台 %.0f° / %.0f°", getAngleDeg(), getTargetDeg())
                    : "! 砲台沒有目標：檢查 AimConstants 的目標座標與 Pinpoint");
        }
    }

    @Override
    public void Stop() {
        mode = Mode.OFF;
        if (crServo != null) crServo.setPower(0.0);
        writtenPower = 0.0;
        // * SERVO 型停程式後關掉 PWM，砲台可以用手轉；下次 setPosition 時 SDK 會自動重開
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
    }

    private void warnMissing(String what, String name) {
        m_object.reportHardwareWarning("Turret", "找不到" + what + " \"" + name + "\"，已略過");
    }

    // =====================================================================
    // 6. 目標角度
    // =====================================================================

    /** 更新 targetRad 與 targetRateRadPerSec */
    private boolean updateTarget() {
        if (!readTarget()) return false;
        if (isServo) {
            targetRad = SwerveMath.angleWrapRad(targetRad + targetRateRadPerSec * leadSec);
        }
        return true;
    }

    private boolean readTarget() {
        targetRateRadPerSec = 0.0;
        switch (mode) {
            case ROBOT_ANGLE:
                targetRad = exactTurn ? manualRad : SwerveMath.angleWrapRad(manualRad);
                targetRateRadPerSec = manualRateRadPerSec;
                return true;
            case FIELD_ANGLE:
                if (aim == null || !aim.hasHeading()) return false;
                targetRad = SwerveMath.angleWrapRad(manualRad - aim.getRobot().headingRad);
                targetRateRadPerSec = -aim.getRobot().omegaRadPerSec;
                return true;
            case AUTO_AIM:
                if (aim == null || !aim.hasSolution()) return false;
                targetRad = target.getTurretRad();
                targetRateRadPerSec = target.getRateRadPerSec();
                return true;
            default:
                return false;
        }
    }

    // =====================================================================
    // 7. CR 型輸出：編碼器 PD + 目標速度前饋，只在兩端之間轉
    // =====================================================================

    private void loopCr(boolean hasTarget) {
        long now = SwerveModule.nanoClock.getAsLong();
        double dtSeconds = SwerveMath.clamp((now - loopNanos) / 1e9, 0.0, 0.1);
        loopNanos = now;
        if (mode == Mode.OFF || mode == Mode.OPEN_LOOP) goalRad = Double.NaN;
        if (mode == Mode.OPEN_LOOP) {
            writePower(SwerveMath.clamp(openLoopPower, -1.0, 1.0) * config.direction);
            return;
        }

        // 7-1 沒目標、讀不到角度、線快被扯到、卡住休息中 → 不出力
        double currentRad = readAngleRad();
        if (hasTarget && !Double.isNaN(currentRad)) {
            goalRad = resolveGoal(targetRad + trimRad, currentRad);
            missRad = SwerveMath.angleWrapRad(targetRad + trimRad - goalRad);
            if (Math.abs(missRad) < 1e-6) missRad = 0.0;
        }
        double errorRad = goalRad - currentRad;
        if (!hasTarget || Double.isNaN(currentRad) || isUnsafe(currentRad, dtSeconds)
                || isStalled(currentRad, errorRad, now, dtSeconds)) {
            pid.reset();
            writePower(0.0);
            return;
        }

        // 7-2 前饋：目標在動時直接給跟得上的功率，不必等誤差累積
        boolean tracking = missRad == 0.0 && Math.abs(targetRateRadPerSec) > kMinRateRadPerSec;
        double power = tracking ? kV * targetRateRadPerSec : 0.0;

        // 7-3 回授：死區內不出力
        if (Math.abs(errorRad) <= deadbandRad) pid.reset();
        else power += pid.calculate(0.0, -errorRad, dtSeconds) + kF * Math.signum(errorRad);
        writePower(SwerveMath.clamp(power * config.direction, -maxPower, maxPower));
    }

    /** 走離上一個目標最近的那一圈；超過兩端就退回一整圈（540° → 180°，方向一樣）；怎樣都轉不到才停在比較近的那一端 */
    private double resolveGoal(double angleRad, double currentRad) {
        double marginRad = multiTurn ? 0.0 : kLimitMarginRad;
        double lowRad = minRad + marginRad, highRad = maxRad - marginRad;
        if (exactTurn && mode == Mode.ROBOT_ANGLE) return SwerveMath.clamp(angleRad, lowRad, highRad);
        // ! 要從上一個目標算，不能從現在的角度算：退到一半時會覺得另一邊比較近，又轉回去
        double fromRad = Double.isNaN(goalRad) ? currentRad : goalRad;
        double turnedRad = fromRad + SwerveMath.angleWrapRad(angleRad - fromRad);
        if (turnedRad > highRad) turnedRad -= 2.0 * Math.PI;
        else if (turnedRad < lowRad) turnedRad += 2.0 * Math.PI;
        if (turnedRad >= lowRad && turnedRad <= highRad) return turnedRad;
        double wantedRad = toRange(angleRad);
        double toLow = Math.abs(SwerveMath.angleWrapRad(wantedRad - lowRad));
        double toHigh = Math.abs(SwerveMath.angleWrapRad(wantedRad - highRad));
        if (Math.abs(toLow - toHigh) < kSwitchEndRad) {
            toLow = Math.abs(currentRad - lowRad);
            toHigh = Math.abs(currentRad - highRad);
        }
        return toLow < toHigh ? lowRad : highRad;
    }

    /** true = 編碼器線鬆了，或砲台已經超出兩端 */
    private boolean isUnsafe(double currentRad, double dtSeconds) {
        boolean unsafe = encoderLost || currentRad > maxRad + kOverTurnRad || currentRad < minRad - kOverTurnRad;
        double before = lostSec;
        lostSec = unsafe ? lostSec + dtSeconds : 0.0;
        if (before < kLostSec && lostSec >= kLostSec) {
            savedAngleRad.remove(config.servoName);
            m_object.reportHardwareWarning("Turret", encoderLost ? "角度突然跳掉，已停止：檢查 \"" + config.encoderName + "\" 接線，砲台擺回正前方再重新 INIT"
                    : "超出兩端，已停止：把線轉鬆，砲台擺回正前方再重新 INIT");
        }
        return unsafe;
    }

    /** 卡住或編碼器斷線的保護 */
    private boolean isStalled(double currentRad, double errorRad, long now, double dtSeconds) {
        if (stallCount >= kStallMaxTries) {
            double neededPower = Math.min(maxPower, pid.kP * Math.abs(errorRad) + kF);
            if (isHardStall() || neededPower < stalledPower + kStallMorePower) return true;
            stallCount = kStallMaxTries - 1;
        }
        if (resting) {
            if (now - restUntilNanos < 0) return true;
            resting = false;
        }
        // 7-4 有在動 → 之前的失敗次數不算
        boolean moved = Math.abs(currentRad - stallAnchorRad) >= kStallMoveRad;
        if (moved) stallCount = 0;
        if (moved || Math.abs(writtenPower) < kStallMinPower) {
            stallAnchorRad = currentRad;
            stallPowerSec = 0.0;
            return false;
        }
        stallPowerSec += Math.abs(writtenPower) * dtSeconds;
        if (stallPowerSec < kStallPowerSec / (1 + stallCount)) return false;   // 再試的那次只給一半

        // 7-5 推了很久都沒動 → 休息
        stalledPower = Math.abs(writtenPower);
        stallPowerSec = 0.0;
        stallCount++;
        resting = true;
        restUntilNanos = now + (long) (kStallRestSec * 1e9);
        if (stallCount >= kStallMaxTries && isHardStall()) {
            m_object.reportHardwareWarning("Turret", "推不動，已停用：檢查 \""
                    + config.encoderName + "\" 接線，或砲台是否卡住");
        }
        return true;
    }

    /** true = 已經很大力（或到功率上限）還是推不動 */
    private boolean isHardStall() {
        return stalledPower >= Math.min(kStallTopPower, 0.95 * maxPower);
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

    /** 角度 → position：同一個角度多轉一圈、少轉一圈也算到 */
    private double resolvePosition(double angleRad) {
        double nowPosition = Double.isNaN(writtenPosition) ? centerPosition : writtenPosition;
        double best = nowPosition;
        double bestCost = Double.POSITIVE_INFINITY;
        for (int turn = -1; turn <= 1; turn++) {
            double position = centerPosition + (angleRad + turn * 2.0 * Math.PI) * positionPerRad;
            double clipped = SwerveMath.clamp(position, minPosition, maxPosition);
            double cost = position == clipped ? Math.abs(position - nowPosition) : 1000.0 + Math.abs(position - clipped);
            if (cost < bestCost) {
                bestCost = cost;
                best = clipped;
            }
        }
        return best;
    }

    /** 量伺服：每圈往 wantedPosition 走一小步 */
    private void stepToPosition() {
        long now = SwerveModule.nanoClock.getAsLong();
        double stepMax = kMeasurePositionPerSec * SwerveMath.clamp((now - loopNanos) / 1e9, 0.0, 0.1);
        loopNanos = now;
        if (Double.isNaN(writtenPosition)) {
            writePosition(wantedPosition);
        } else if (writtenPosition != wantedPosition) {
            writtenPosition += SwerveMath.clamp(wantedPosition - writtenPosition, -stepMax, stepMax);
            servo.setPosition(writtenPosition);
        }
    }

    private void writePosition(double position) {
        if (Math.abs(position - writtenPosition) <= kPositionWriteTolerance) return;
        if (Double.isNaN(estimatedPosition)) {   // 開機後第一次不知道伺服在哪裡，當作要轉半圈
            estimatedPosition = position + 0.5;
            estimateNanos = SwerveModule.nanoClock.getAsLong();
        } else estimateAngleRad();               // 先算完上一個命令走到哪裡
        servo.setPosition(position);
        writtenPosition = position;
    }
}
