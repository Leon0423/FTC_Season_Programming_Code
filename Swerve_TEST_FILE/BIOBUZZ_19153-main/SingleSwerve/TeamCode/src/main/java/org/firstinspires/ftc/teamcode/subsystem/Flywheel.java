package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.config.Config;

public class Flywheel extends OpBehavior {
    public static double ENCODER_TICKS_PER_REV = 28.0;
    private static final double VELOCITY_WRITE_EPSILON = 5.0; // ticks/sec (~10 RPM，避免微幅抖動重複寫入)

    private Flywheel() {
    }

    private static Flywheel m_instance;

    static {
        m_instance = new Flywheel();
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    public static Flywheel getInstance() {
        return m_instance;
    }

    private DcMotorEx m_flywheel;
    private double targetRPM;
    public boolean isRegular;

    // 硬體寫入快取：目標沒變就不送 bus 指令
    private boolean m_lastRunning = false;
    private double m_lastWrittenTPS = Double.NaN;

    @Override
    public void Init() {
        // 重置單例狀態，避免跨 OpMode 殘留
        m_flywheel = null;
        targetRPM = 0;
        isRegular = false;
        m_lastRunning = false;
        m_lastWrittenTPS = Double.NaN;

        if (!Config.isFlywheelEnable) {
            return;
        }
        m_flywheel = m_object.hardwareMap.tryGet(DcMotorEx.class, Config.flywheel.name);
        if (m_flywheel == null) {
            m_object.reportHardwareWarning("Flywheel", "找不到馬達 \"" + Config.flywheel.name + "\"，已自動略過");
            return;
        }
        m_flywheel.setDirection(Config.flywheel.direction);
        m_flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        if (Config.flywheelPIDF != null
                && (Config.flywheelPIDF.p != 0 || Config.flywheelPIDF.i != 0
                || Config.flywheelPIDF.d != 0 || Config.flywheelPIDF.f != 0)) {
            m_flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, Config.flywheelPIDF);
        }
        m_flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m_flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m_flywheel.setPower(0);
    }

    @Override
    public void Start() {
        if (targetRPM != 0) {
            isRegular = true;
        }
    }

    @Override
    public void Loop() {
        if (m_flywheel == null) {
            return;
        }

        if (!isRegular) {
            if (Config.targetRPM != 0) {
                targetRPM = Config.targetRPM; // 測試模式
            } else {
                targetRPM = getTargetRPM(AimTarget.getInstance().distance());
            }
        }

        if (Config.isFlywheelEnable && targetRPM > 0) {
            double targetTPS = RPM2TickPerSec(targetRPM);
            if (!m_lastRunning || Double.isNaN(m_lastWrittenTPS)
                    || Math.abs(targetTPS - m_lastWrittenTPS) > VELOCITY_WRITE_EPSILON) {
                m_flywheel.setVelocity(targetTPS);
                m_lastRunning = true;
                m_lastWrittenTPS = targetTPS;
            }
        } else if (m_lastRunning) {
            // 使用 setPower(0) 搭配 FLOAT 讓飛輪自然滑行停下，避免 setVelocity(0) 反轉急煞
            m_flywheel.setPower(0);
            m_lastRunning = false;
            m_lastWrittenTPS = Double.NaN;
        }

        if (Debug.isLogCycle()) {
            Debug.Log("current RPM", TickPerSec2RPM(m_flywheel.getVelocity()));
        }
    }

    @Override
    public void Stop() {
        if (m_flywheel != null) {
            m_flywheel.setPower(0);
            m_flywheel = null;
        }
        targetRPM = 0;
        isRegular = false;
        m_lastRunning = false;
        m_lastWrittenTPS = Double.NaN;
    }

    public void setTargetRPM(double RPM) {
        targetRPM = RPM;
        isRegular = (RPM != 0);
    }

    public double getCurrentRPM() {
        if (m_flywheel == null) {
            return 0.0;
        }
        return TickPerSec2RPM(m_flywheel.getVelocity());
    }

    private double RPM2TickPerSec(double RPM) {
        double ticksPerRev = Math.max(1.0, ENCODER_TICKS_PER_REV);
        return RPM / 60.0 * ticksPerRev;
    }

    private double TickPerSec2RPM(double tickPerSec) {
        double ticksPerRev = Math.max(1.0, ENCODER_TICKS_PER_REV);
        return tickPerSec * 60.0 / ticksPerRev;
    }

    // 線性插值查表（距離單位：inch -> 飛輪轉速：RPM）
    private static final double[] DIST_TABLE = {36.0, 37.0, 39.0, 42.0, 44.0, 48.0, 49.0, 50.0, 51.0, 61.0};
    private static final double[] RPM_TABLE = {3375.0, 3375.0, 3375.0, 3380.0, 3380.0, 3390.0, 3530.0, 3470.0, 3480.0, 3670.0};

    public static double getTargetRPM(double distanceInch) {
        if (distanceInch <= DIST_TABLE[0]) return RPM_TABLE[0];
        int last = DIST_TABLE.length - 1;
        if (distanceInch >= DIST_TABLE[last]) return RPM_TABLE[last];
        for (int i = 0; i < last; i++) {
            if (distanceInch >= DIST_TABLE[i] && distanceInch <= DIST_TABLE[i + 1]) {
                double t = (distanceInch - DIST_TABLE[i]) / (DIST_TABLE[i + 1] - DIST_TABLE[i]);
                return RPM_TABLE[i] + t * (RPM_TABLE[i + 1] - RPM_TABLE[i]);
            }
        }
        return RPM_TABLE[last];
    }
}
