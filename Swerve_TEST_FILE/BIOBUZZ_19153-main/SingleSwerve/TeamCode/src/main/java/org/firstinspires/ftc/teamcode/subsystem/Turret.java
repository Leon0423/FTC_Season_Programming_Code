package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.PIDFController;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.config.util.TurretConfig;

/**
 * 砲台：支援位置型 Servo 與連續旋轉 CR Servo（搭配類比絕對編碼器）
 *
 *   角度一律是「相對車頭」的 deg：0° = 正前方，逆時針為正，範圍 -180 ~ 180
 *
 * 檔案分區：
 *   1. 單例
 *   2. 欄位
 *   3. 目標設定
 *   4. 角度讀取與到位判斷
 *   5. 生命週期
 *   6. 目標角度計算
 *   7. CR Mode 輸出
 *   8. Servo Mode 輸出
 */
public class Turret extends OpBehavior {
    public enum TargetMode {
        AUTO_AIM,
        ROBOT_RELATIVE,
        FIELD_RELATIVE,
        AIM_POINT
    }

    private static final double SERVO_WRITE_EPSILON = 0.0015;
    private static final double CR_WRITE_EPSILON = 0.015;
    // 目標角度變化低於此值視為靜止，不給速度前饋（避免定位雜訊讓砲台抖動）
    private static final double MIN_FEEDFORWARD_RATE_DEG_PER_SEC = 5.0;

    // 堵轉保護：大功率輸出卻持續讀不到轉動 → 停一下再試，連續失敗就停到 OpMode 結束
    private static final double STALL_MIN_POWER = 0.5;
    private static final double STALL_MIN_MOVE_DEG = 2.0;
    private static final long STALL_TIME_NANOS = 500_000_000L;
    private static final long STALL_RETRY_NANOS = 1_000_000_000L;
    private static final int STALL_MAX_RETRIES = 3;

    // =====================================================================
    // 1. 單例
    // =====================================================================

    private static final Turret m_instance = new Turret();

    static {
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    private Turret() {
    }

    public static Turret getInstance() {
        return m_instance;
    }

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private final TurretConfig config = Config.turretConfig;
    private TurretConfig.Mode m_mode = TurretConfig.Mode.SERVO;

    // 目標
    private TargetMode m_targetMode = TargetMode.AUTO_AIM;
    private double m_manualTargetDeg = 0.0;
    private double m_targetPointX = 0.0;
    private double m_targetPointY = 0.0;
    private final AimTarget.AimSolution m_pointSolution = new AimTarget.AimSolution();
    private double m_targetDeg = 0.0;
    private double m_targetRateDegPerSec = 0.0;

    // Servo Mode
    private Servo m_turret;
    private double m_lastPosition;
    private double m_lastWrittenPosition = Double.NaN;

    // CR Mode
    private CRServo m_crTurret;
    private AnalogInput m_encoder;
    private final PIDFController m_pidf = new PIDFController(0.0, 0.0, 0.0);
    private double m_currentAngleDeg = 0.0;
    private double m_lastWrittenPower = Double.NaN;

    // CR Mode 堵轉保護
    private double m_stallRefDeg = 0.0;
    private long m_stallRefNanos = 0L;
    private long m_stallPauseUntilNanos = 0L;
    private int m_stallCount = 0;

    // =====================================================================
    // 3. 目標設定
    // =====================================================================

    /** 恢復由 AimTarget 子系統自動瞄準目標 */
    public void setAutoAim() {
        m_targetMode = TargetMode.AUTO_AIM;
    }

    /** ROBOT_RELATIVE：相對車頭；FIELD_RELATIVE：場地絕對方向（自動扣掉車身旋轉）。逆時針為正 */
    public void setTargetMode(TargetMode mode, double angleDeg) {
        m_targetMode = (mode != null) ? mode : TargetMode.AUTO_AIM;
        m_manualTargetDeg = AngleUnit.normalizeDegrees(angleDeg);
    }

    /** 持續瞄準場地座標 (x, y)（單位 in，自動套用砲台偏移與車身旋轉） */
    public void setTargetPoint(double x, double y) {
        m_targetMode = TargetMode.AIM_POINT;
        m_targetPointX = x;
        m_targetPointY = y;
        // 一開始就太靠近目標點時，維持目前的目標角度
        m_pointSolution.turretRad = Math.toRadians(m_targetDeg);
    }

    // =====================================================================
    // 4. 角度讀取與到位判斷
    // =====================================================================

    /** CR 模式：編碼器角度；Servo 模式：由下達的位置換算（deg） */
    public double getCurrentAngleDeg() {
        if (m_mode == TurretConfig.Mode.CR) {
            return m_currentAngleDeg;
        }
        double denom = config.DIRECTION * config.GEAR_RATIO;
        if (Math.abs(denom) < 1e-6) {
            return 0.0;
        }
        return AngleUnit.normalizeDegrees((m_lastPosition - config.TURRET_CENTER) * config.SERVO_RANGE_DEG / denom);
    }

    /** 是否已轉到目標誤差內；停用、沒有硬體或讀不到編碼器時回傳 true，避免自動卡住 */
    public boolean isAtTarget(double toleranceDeg) {
        if (!Config.isTurretEnable || (m_turret == null && m_crTurret == null)) {
            return true;
        }
        double currentDeg = (m_mode == TurretConfig.Mode.CR) ? readEncoderAngleDeg() : getCurrentAngleDeg();
        if (!Double.isFinite(currentDeg)) {
            return true;
        }
        updateTarget();
        // ! 容許誤差不可小於 CR 死區：死區內砲台不會再動，會永遠等不到
        double minToleranceDeg = (m_mode == TurretConfig.Mode.CR) ? config.CR_DEADBAND_DEG + 0.5 : 0.5;
        double toleranceAbsDeg = Math.max(minToleranceDeg, Math.abs(toleranceDeg));
        return Math.abs(AngleUnit.normalizeDegrees(m_targetDeg - currentDeg)) <= toleranceAbsDeg;
    }

    /** 編碼器角度（deg，已扣 offset）；讀不到回傳 NaN */
    private double readEncoderAngleDeg() {
        double rangeVolts = config.ANALOG_MAX_VOLTS - config.ANALOG_MIN_VOLTS;
        double volts = (m_encoder != null) ? m_encoder.getVoltage() : Double.NaN;
        if (!Double.isFinite(volts) || !(rangeVolts > 0.0)) {
            return Double.NaN;
        }
        double rawDeg = Range.clip((volts - config.ANALOG_MIN_VOLTS) / rangeVolts, 0.0, 1.0) * 360.0;
        return AngleUnit.normalizeDegrees((rawDeg - config.ENCODER_OFFSET_DEG) * config.ENCODER_DIRECTION);
    }

    // =====================================================================
    // 5. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        // 5-1 重置單例狀態，避免跨 OpMode 殘留
        resetState();
        m_mode = Config.getTurretMode();
        if (!Config.isTurretEnable) {
            return;
        }

        // 5-2 CR Mode：伺服 + 編碼器
        if (m_mode == TurretConfig.Mode.CR) {
            m_crTurret = m_object.hardwareMap.tryGet(CRServo.class, Config.turret.name);
            m_encoder = m_object.hardwareMap.tryGet(AnalogInput.class, config.ENCODER_NAME);
            if (m_crTurret == null) {
                m_object.reportHardwareWarning("Turret", "找不到 CRServo \"" + Config.turret.name + "\"，已自動略過");
            } else {
                writeCRPower(0.0);
            }
            if (m_encoder == null) {
                m_object.reportHardwareWarning("Turret", "找不到類比編碼器 \"" + config.ENCODER_NAME + "\"，已自動略過");
            }
            double initialDeg = readEncoderAngleDeg();
            if (Double.isFinite(initialDeg)) {
                m_currentAngleDeg = initialDeg;
            }
            return;
        }

        // 5-3 Servo Mode
        m_turret = m_object.hardwareMap.tryGet(Servo.class, Config.turret.name);
        if (m_turret == null) {
            m_object.reportHardwareWarning("Turret", "找不到 Servo \"" + Config.turret.name + "\"，已自動略過");
            return;
        }
        m_lastPosition = Range.clip(config.TURRET_CENTER, config.MIN_POSITION, config.MAX_POSITION);
        writeServoPosition(m_lastPosition);
    }

    @Override
    public void Start() {
        m_pidf.reset();
    }

    @Override
    public void Loop() {
        updateTarget();
        if (m_mode == TurretConfig.Mode.CR) {
            loopCR();
        } else if (m_turret != null) {
            m_lastPosition = resolveServoPosition(m_targetDeg);
            if (Config.isTurretEnable) {
                writeServoPosition(m_lastPosition);
            }
        }
    }

    @Override
    public void Stop() {
        if (m_crTurret != null) {
            m_crTurret.setPower(0.0);
        }
        resetState();
    }

    private void resetState() {
        m_targetMode = TargetMode.AUTO_AIM;
        m_manualTargetDeg = 0.0;
        m_targetPointX = 0.0;
        m_targetPointY = 0.0;
        m_pointSolution.reset();
        m_targetDeg = 0.0;
        m_targetRateDegPerSec = 0.0;
        m_turret = null;
        m_lastWrittenPosition = Double.NaN;
        m_crTurret = null;
        m_encoder = null;
        m_pidf.reset();
        m_currentAngleDeg = 0.0;
        m_lastWrittenPower = Double.NaN;
        m_stallRefNanos = 0L;
        m_stallPauseUntilNanos = 0L;
        m_stallCount = 0;
    }

    // =====================================================================
    // 6. 目標角度計算
    // =====================================================================

    /** 依 TargetMode 更新 m_targetDeg（deg）與它的變化率 m_targetRateDegPerSec（deg/s） */
    private void updateTarget() {
        Follower follower = Drivetrain.getInstance().getFollower();
        double targetRateRad = 0.0;
        switch (m_targetMode) {
            case ROBOT_RELATIVE:
                m_targetDeg = m_manualTargetDeg;
                break;
            case FIELD_RELATIVE:
                double robotHeadingDeg = (follower != null) ? Math.toDegrees(follower.pose().heading()) : 0.0;
                m_targetDeg = AngleUnit.normalizeDegrees(m_manualTargetDeg - robotHeadingDeg);
                targetRateRad = (follower != null) ? -follower.velocity().omega : 0.0;
                break;
            case AIM_POINT:
                if (follower != null) {
                    m_pointSolution.solve(follower, config, m_targetPointX, m_targetPointY);
                    m_targetDeg = Math.toDegrees(m_pointSolution.turretRad);
                    targetRateRad = m_pointSolution.turretRateRadPerSec;
                }
                break;
            case AUTO_AIM:
            default:
                m_targetDeg = Math.toDegrees(AimTarget.getInstance().turretTheta());
                targetRateRad = AimTarget.getInstance().turretRateRadPerSec();
                break;
        }
        m_targetRateDegPerSec = Math.toDegrees(targetRateRad);
    }

    // =====================================================================
    // 7. CR Mode 輸出：編碼器閉迴路 PIDF + 目標速度前饋，取最短路徑
    // =====================================================================

    private void loopCR() {
        if (m_crTurret == null) {
            return;
        }
        // 7-1 停用、讀不到編碼器、堵轉暫停中 → 停
        double currentDeg = readEncoderAngleDeg();
        if (Double.isFinite(currentDeg)) {
            m_currentAngleDeg = currentDeg;
        }
        if (!Config.isTurretEnable || !Double.isFinite(currentDeg) || isStalled(currentDeg)) {
            m_pidf.reset();
            writeCRPower(0.0);
            return;
        }

        // 7-2 前饋：目標在動時，直接給「跟得上目標」的功率，不必等誤差累積
        double output = (Math.abs(m_targetRateDegPerSec) > MIN_FEEDFORWARD_RATE_DEG_PER_SEC)
                ? config.CR_KV * m_targetRateDegPerSec
                : 0.0;

        // 7-3 回授：死區外才修正
        double maxPower = Range.clip(Math.abs(config.CR_MAX_POWER), 0.0, 1.0);
        double errorDeg = AngleUnit.normalizeDegrees(m_targetDeg - currentDeg);
        if (Math.abs(errorDeg) <= config.CR_DEADBAND_DEG) {
            m_pidf.reset();
        } else {
            m_pidf.setCoefficients(config.CR_KP, config.CR_KI, config.CR_KD, 0.0)
                    .setOutputRange(-maxPower, maxPower);
            // target = 0, current = -errorDeg -> 內部誤差為 +errorDeg，避免跨越 ±180° 時微分爆衝
            output += m_pidf.calculate(0.0, -errorDeg) + config.CR_KF * Math.signum(errorDeg);
        }
        writeCRPower(Range.clip(output * config.DIRECTION, -maxPower, maxPower));
    }

    /**
     * 堵轉 / 編碼器斷線保護：回傳 true 時這一圈要停止輸出
     * ! 編碼器斷線時讀到的是固定的 0 V（不是 NaN），不檢查的話 CR Servo 會全速一直轉、扯斷線材
     */
    private boolean isStalled(double currentDeg) {
        if (m_stallCount >= STALL_MAX_RETRIES) {
            return true;
        }
        long now = System.nanoTime();
        if (now < m_stallPauseUntilNanos) {
            m_stallRefNanos = now;
            return true;
        }
        boolean moved = Math.abs(AngleUnit.normalizeDegrees(currentDeg - m_stallRefDeg)) >= STALL_MIN_MOVE_DEG;
        if (moved) {
            m_stallCount = 0;
        }
        boolean pushing = Math.abs(m_lastWrittenPower) >= STALL_MIN_POWER;
        if (moved || !pushing || m_stallRefNanos == 0L) {
            m_stallRefDeg = currentDeg;
            m_stallRefNanos = now;
            return false;
        }
        if (now - m_stallRefNanos < STALL_TIME_NANOS) {
            return false;
        }
        m_stallCount++;
        m_stallPauseUntilNanos = now + STALL_RETRY_NANOS;
        m_object.reportHardwareWarning("Turret", (m_stallCount < STALL_MAX_RETRIES)
                ? "輸出中但編碼器沒有變化，暫停 1 秒後重試"
                : "多次重試仍不動，已停用；請檢查 \"" + config.ENCODER_NAME + "\" 接線或是否卡住");
        return true;
    }

    private void writeCRPower(double power) {
        if (Double.isNaN(m_lastWrittenPower)
                || Math.abs(power - m_lastWrittenPower) > CR_WRITE_EPSILON
                || (power == 0.0 && m_lastWrittenPower != 0.0)) {
            m_crTurret.setPower(power);
            m_lastWrittenPower = power;
        }
    }

    // =====================================================================
    // 8. Servo Mode 輸出
    // =====================================================================

    private void writeServoPosition(double position) {
        if (Double.isNaN(m_lastWrittenPosition)
                || Math.abs(position - m_lastWrittenPosition) > SERVO_WRITE_EPSILON) {
            m_turret.setPosition(position);
            m_lastWrittenPosition = position;
        }
    }

    /**
     * 同時評估目標角度及 ±360° 等價角：
     * 1. 若有多個合法解（重疊區），選離上一次位置最近者以避免邊界來回抖動。
     * 2. 若僅有一個合法解（如 TurretCenter=0.8 時的負角區），自動從另一側跨圈對準。
     * 3. 若皆超出限位，選距離限位邊界最近的解並截斷於 [MIN_POSITION, MAX_POSITION]。
     */
    private double resolveServoPosition(double turretDeg) {
        boolean foundValid = false;
        double bestValidPos = m_lastPosition;
        double bestValidDist = Double.POSITIVE_INFINITY;

        double bestFallbackPos = m_lastPosition;
        double bestFallbackOvershoot = Double.POSITIVE_INFINITY;

        double scale = (config.DIRECTION * config.GEAR_RATIO) / config.SERVO_RANGE_DEG;

        for (int k = -1; k <= 1; k++) {
            double candidatePos = config.TURRET_CENTER + (turretDeg + 360.0 * k) * scale;
            double clipped = Range.clip(candidatePos, config.MIN_POSITION, config.MAX_POSITION);

            if (candidatePos == clipped) {
                double dist = Math.abs(candidatePos - m_lastPosition);
                if (dist < bestValidDist) {
                    foundValid = true;
                    bestValidDist = dist;
                    bestValidPos = candidatePos;
                }
            } else {
                double overshoot = Math.abs(candidatePos - clipped);
                if (overshoot < bestFallbackOvershoot) {
                    bestFallbackOvershoot = overshoot;
                    bestFallbackPos = clipped;
                }
            }
        }
        return foundValid ? bestValidPos : bestFallbackPos;
    }
}
