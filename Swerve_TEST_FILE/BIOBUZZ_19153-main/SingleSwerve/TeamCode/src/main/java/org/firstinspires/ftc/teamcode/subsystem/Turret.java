package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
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

public class Turret extends OpBehavior {
    public enum TargetMode {
        AUTO_AIM,
        ROBOT_RELATIVE,
        FIELD_RELATIVE,
        AIM_POINT
    }

    private static final double SERVO_WRITE_EPSILON = 0.0015;
    private static final double CR_WRITE_EPSILON = 0.015;

    private final TurretConfig config;

    private Turret(TurretConfig config) {
        this.config = config;
    }

    private static Turret m_instance;

    static {
        m_instance = new Turret(Config.turretConfig);
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    public static Turret getInstance() {
        return m_instance;
    }

    private TurretConfig.Mode m_mode = TurretConfig.Mode.SERVO;
    private TargetMode m_targetMode = TargetMode.AUTO_AIM;
    private double m_manualTargetDeg = 0.0;
    private double m_targetPointX = 0.0;
    private double m_targetPointY = 0.0;
    private double m_lastTargetAngleDeg = 0.0;

    // Servo Mode
    private Servo m_turret;
    private double m_lastPosition;
    private double m_lastWrittenPosition = Double.NaN;

    // CR Mode
    private CRServo m_crTurret;
    private AnalogInput m_encoder;
    private PIDFController m_pidf;
    private double m_currentAngleDeg = 0.0;
    private double m_lastWrittenPower = Double.NaN;
    private double m_lastKp = Double.NaN;
    private double m_lastKi = Double.NaN;
    private double m_lastKd = Double.NaN;
    private double m_lastMaxPower = Double.NaN;

    @Override
    public void Init() {
        m_mode = Config.getTurretMode();
        m_targetMode = TargetMode.AUTO_AIM;
        m_manualTargetDeg = 0.0;
        m_targetPointX = 0.0;
        m_targetPointY = 0.0;
        m_lastTargetAngleDeg = 0.0;
        m_turret = null;
        m_crTurret = null;
        m_encoder = null;
        m_pidf = null;
        m_currentAngleDeg = 0.0;
        m_lastWrittenPosition = Double.NaN;
        m_lastWrittenPower = Double.NaN;
        m_lastKp = Double.NaN;
        m_lastKi = Double.NaN;
        m_lastKd = Double.NaN;
        m_lastMaxPower = Double.NaN;

        if (!Config.isTurretEnable) {
            return;
        }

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
            if (m_crTurret != null && m_encoder != null) {
                m_pidf = new PIDFController(config.CR_KP, config.CR_KI, config.CR_KD, 0.0);
                m_pidf.reset();

                double initialAngle = readEncoderAngleDeg();
                if (Double.isFinite(initialAngle)) {
                    m_currentAngleDeg = initialAngle;
                }
            }
        } else {
            m_turret = m_object.hardwareMap.tryGet(Servo.class, Config.turret.name);
            if (m_turret == null) {
                m_object.reportHardwareWarning("Turret", "找不到 Servo \"" + Config.turret.name + "\"，已自動略過");
                return;
            }
            m_lastPosition = Range.clip(config.TURRET_CENTER, config.MIN_POSITION, config.MAX_POSITION);
            writeServoPosition(m_lastPosition);
        }
    }

    @Override
    public void Start() {
        if (m_pidf != null) {
            m_pidf.reset();
        }
    }

    @Override
    public void Loop() {
        double turretTheta = resolveTargetAngleDeg();
        m_lastTargetAngleDeg = turretTheta;
        if (m_mode == TurretConfig.Mode.CR) {
            loopCR(turretTheta);
        } else {
            loopServo(turretTheta);
        }
    }

    /** 依目前 TargetMode 解析實際要對準的機身相對角度（deg，[-180, 180]） */
    private double resolveTargetAngleDeg() {
        switch (m_targetMode) {
            case ROBOT_RELATIVE:
                return AngleUnit.normalizeDegrees(m_manualTargetDeg);
            case FIELD_RELATIVE: {
                Follower follower = Drivetrain.getInstance().getFollower();
                double robotHeadingDeg = (follower != null) ? Math.toDegrees(follower.pose().heading()) : 0.0;
                return AngleUnit.normalizeDegrees(m_manualTargetDeg - robotHeadingDeg);
            }
            case AIM_POINT: {
                Follower follower = Drivetrain.getInstance().getFollower();
                if (follower == null) {
                    return m_lastTargetAngleDeg;
                }
                Pose robotPose = follower.pose();
                double h = robotPose.heading();
                double cosH = Math.cos(h);
                double sinH = Math.sin(h);
                double turretX = robotPose.x() + config.TURRET_OFFSET_X * cosH - config.TURRET_OFFSET_Y * sinH;
                double turretY = robotPose.y() + config.TURRET_OFFSET_X * sinH + config.TURRET_OFFSET_Y * cosH;
                double dX = m_targetPointX - turretX;
                double dY = m_targetPointY - turretY;
                if (Math.hypot(dX, dY) < config.MIN_AIM_DISTANCE) {
                    return m_lastTargetAngleDeg;
                }
                return Math.toDegrees(AngleUnit.normalizeRadians(Math.atan2(dY, dX) - h));
            }
            case AUTO_AIM:
            default:
                return Math.toDegrees(AimTarget.getInstance().turretTheta());
        }
    }

    /** 設定砲塔朝向（相對於車身，0° = 車頭正前方，逆時針為正） */
    public void setTargetAngleDeg(double angleDeg) {
        m_targetMode = TargetMode.ROBOT_RELATIVE;
        m_manualTargetDeg = AngleUnit.normalizeDegrees(angleDeg);
    }

    /** 設定砲塔朝向（相對於場地絕對方向，自動扣掉車身旋轉） */
    public void setFieldAngleDeg(double fieldAngleDeg) {
        m_targetMode = TargetMode.FIELD_RELATIVE;
        m_manualTargetDeg = AngleUnit.normalizeDegrees(fieldAngleDeg);
    }

    /** 設定砲塔持續瞄準場地上的指定座標點 (x, y)（單位：in，自動套用砲塔偏移與車身旋轉補償） */
    public void setTargetPoint(double x, double y) {
        m_targetMode = TargetMode.AIM_POINT;
        m_targetPointX = x;
        m_targetPointY = y;
    }

    /** 設定砲塔持續瞄準指定 Pose 座標點 */
    public void setTargetPoint(Pose targetPoint) {
        if (targetPoint != null) {
            setTargetPoint(targetPoint.x(), targetPoint.y());
        }
    }

    /** 恢復由 AimTarget 子系統自動瞄準目標 */
    public void setAutoAim() {
        m_targetMode = TargetMode.AUTO_AIM;
    }

    public void setTargetMode(TargetMode mode, double angleDeg) {
        m_targetMode = (mode != null) ? mode : TargetMode.AUTO_AIM;
        m_manualTargetDeg = AngleUnit.normalizeDegrees(angleDeg);
    }

    public TargetMode getTargetMode() {
        return m_targetMode;
    }

    /** 回傳目前實際目標角度（機身相對角度，deg） */
    public double getTargetAngleDeg() {
        return resolveTargetAngleDeg();
    }

    /** 檢查砲塔是否已旋轉至目標誤差內（CR 模式比對編碼器；Servo 模式視為已下達位置；停用/無硬體時回傳 true 避免自動卡住） */
    public boolean isAtTarget(double toleranceDeg) {
        if (!Config.isTurretEnable || (m_turret == null && m_crTurret == null)) {
            return true;
        }
        double targetDeg = resolveTargetAngleDeg();
        double tol = Math.max(0.5, Math.abs(toleranceDeg));
        if (m_mode == TurretConfig.Mode.CR) {
            double currentDeg = readEncoderAngleDeg();
            if (!Double.isFinite(currentDeg)) {
                return true;
            }
            m_currentAngleDeg = currentDeg;
            return Math.abs(AngleUnit.normalizeDegrees(targetDeg - currentDeg)) <= tol;
        }
        return Math.abs(AngleUnit.normalizeDegrees(targetDeg - getCurrentAngleDeg())) <= tol;
    }

    private void loopServo(double turretDeg) {
        if (m_turret == null) {
            return;
        }
        double targetPosition = resolveServoPosition(turretDeg);
        m_lastPosition = targetPosition;
        if (Config.isTurretEnable) {
            writeServoPosition(targetPosition);
        }
    }

    /**
     * CR Mode：使用 AnalogInput 類比絕對編碼器回授，取 360° 最短路徑誤差進行閉迴路 PIDF 控制。
     */
    private void loopCR(double targetDeg) {
        if (m_crTurret == null || m_encoder == null || m_pidf == null) {
            return;
        }
        if (!Config.isTurretEnable) {
            writeCRPower(0.0);
            m_pidf.reset();
            return;
        }

        double currentDeg = readEncoderAngleDeg();
        if (!Double.isFinite(currentDeg)) {
            writeCRPower(0.0);
            m_pidf.reset();
            return;
        }
        m_currentAngleDeg = currentDeg;

        // 無限制 360° 連續旋轉：取 [-180°, 180°] 最短路徑誤差
        double errorDeg = AngleUnit.normalizeDegrees(targetDeg - currentDeg);
        if (Math.abs(errorDeg) <= config.CR_DEADBAND_DEG) {
            m_pidf.reset();
            writeCRPower(0.0);
            return;
        }

        double maxPower = Range.clip(Math.abs(config.CR_MAX_POWER), 0.0, 1.0);
        if (config.CR_KP != m_lastKp || config.CR_KI != m_lastKi
                || config.CR_KD != m_lastKd || maxPower != m_lastMaxPower) {
            m_pidf.setCoefficients(config.CR_KP, config.CR_KI, config.CR_KD, 0.0)
                    .setOutputRange(-maxPower, maxPower);
            m_lastKp = config.CR_KP;
            m_lastKi = config.CR_KI;
            m_lastKd = config.CR_KD;
            m_lastMaxPower = maxPower;
        }

        // target = 0, current = -errorDeg -> 內部誤差為 +errorDeg，避免跨越 ±180° 時微分爆衝
        double pidOutput = m_pidf.calculate(0.0, -errorDeg);
        double ffOutput = config.CR_KF * Math.signum(errorDeg);
        double power = Range.clip((pidOutput + ffOutput) * config.DIRECTION, -maxPower, maxPower);
        writeCRPower(power);
    }

    private void writeServoPosition(double position) {
        if (Double.isNaN(m_lastWrittenPosition)
                || Math.abs(position - m_lastWrittenPosition) > SERVO_WRITE_EPSILON) {
            m_turret.setPosition(position);
            m_lastWrittenPosition = position;
        }
    }

    private void writeCRPower(double power) {
        if (Double.isNaN(m_lastWrittenPower)
                || Math.abs(power - m_lastWrittenPower) > CR_WRITE_EPSILON
                || (power == 0.0 && m_lastWrittenPower != 0.0)) {
            m_crTurret.setPower(power);
            m_lastWrittenPower = power;
        }
    }

    /**
     * 同時評估 turretTheta 及 ±360° 等價角：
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
            double candidateDeg = turretDeg + 360.0 * k;
            double candidatePos = config.TURRET_CENTER + candidateDeg * scale;

            if (candidatePos >= config.MIN_POSITION && candidatePos <= config.MAX_POSITION) {
                double dist = Math.abs(candidatePos - m_lastPosition);
                if (!foundValid || dist < bestValidDist) {
                    foundValid = true;
                    bestValidDist = dist;
                    bestValidPos = candidatePos;
                }
            } else if (!foundValid) {
                double clipped = Range.clip(candidatePos, config.MIN_POSITION, config.MAX_POSITION);
                double overshoot = Math.abs(candidatePos - clipped);
                if (overshoot < bestFallbackOvershoot) {
                    bestFallbackOvershoot = overshoot;
                    bestFallbackPos = clipped;
                }
            }
        }

        return foundValid ? bestValidPos : bestFallbackPos;
    }

    private double readEncoderAngleDeg() {
        double rawDeg = getEncoderRawDeg();
        if (!Double.isFinite(rawDeg)) {
            return Double.NaN;
        }
        return AngleUnit.normalizeDegrees((rawDeg - config.ENCODER_OFFSET_DEG) * config.ENCODER_DIRECTION);
    }

    public double getEncoderVolts() {
        if (m_encoder == null) {
            return Double.NaN;
        }
        return m_encoder.getVoltage();
    }

    public double getEncoderRawDeg() {
        double volts = getEncoderVolts();
        double range = config.ANALOG_MAX_VOLTS - config.ANALOG_MIN_VOLTS;
        if (!Double.isFinite(volts) || !Double.isFinite(range) || range <= 0.0) {
            return Double.NaN;
        }
        double fraction = Range.clip((volts - config.ANALOG_MIN_VOLTS) / range, 0.0, 1.0);
        return fraction * 360.0;
    }

    public TurretConfig.Mode getMode() {
        return m_mode;
    }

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

    @Override
    public void Stop() {
        if (m_crTurret != null) {
            m_crTurret.setPower(0.0);
            m_crTurret = null;
        }
        m_turret = null;
        m_encoder = null;
        m_pidf = null;
        m_lastWrittenPosition = Double.NaN;
        m_lastWrittenPower = Double.NaN;
        m_targetMode = TargetMode.AUTO_AIM;
        m_manualTargetDeg = 0.0;
        m_targetPointX = 0.0;
        m_targetPointY = 0.0;
        m_lastTargetAngleDeg = 0.0;
    }
}
