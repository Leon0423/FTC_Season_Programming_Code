package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.config.Config;

/**
 * 飛輪：預設依目標距離查表決定轉速，也可手動指定或停機
 *
 * 檔案分區：
 *   1. 單例
 *   2. 欄位
 *   3. 轉速設定與讀取
 *   4. 生命週期
 *   5. 馬達輸出
 *   6. 距離 → 轉速查表
 */
public class Flywheel extends OpBehavior {
    public static double ENCODER_TICKS_PER_REV = 28.0;
    private static final double VELOCITY_WRITE_EPSILON = 5.0; // ticks/sec (~10 RPM，避免微幅抖動重複寫入)

    private static final double READY_TOLERANCE_RPM = 100.0;  // 差這麼多以內就可以射球

    // =====================================================================
    // 1. 單例
    // =====================================================================

    private static final Flywheel m_instance = new Flywheel();

    static {
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    private Flywheel() {
    }

    public static Flywheel getInstance() {
        return m_instance;
    }

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private DcMotorEx m_flywheel;
    private double m_manualRPM = 0.0;
    private boolean m_isManual = false;          // false = 依距離查表
    private double m_writtenTPS = 0.0;           // 上次寫進馬達的轉速（ticks/sec）；0 = 停止

    // =====================================================================
    // 3. 轉速設定與讀取
    // =====================================================================

    /** 手動指定轉速；0 = 恢復依距離查表（auto-planner 產生的程式就是這樣用），要停機請用 stopWheel() */
    public void setTargetRPM(double RPM) {
        m_manualRPM = RPM;
        m_isManual = (RPM != 0);
    }

    /** 停下飛輪（自由滑行），直到下一次 setTargetRPM() */
    public void stopWheel() {
        m_manualRPM = 0.0;
        m_isManual = true;
    }

    public double getCurrentRPM() {
        return (m_flywheel != null) ? m_flywheel.getVelocity() * 60.0 / ticksPerRev() : 0.0;
    }

    /**
     * 轉速是否已到目標（可以射球）
     * ! 可能一直到不了（電池低、卡球），等待時要加逾時；停用或沒有馬達時回傳 true，避免自動卡住
     */
    public boolean isAtSpeed() {
        if (!Config.isFlywheelEnable || m_flywheel == null) {
            return true;
        }
        double targetRPM = resolveTargetRPM();
        return targetRPM > 0.0 && Math.abs(getCurrentRPM() - targetRPM) <= READY_TOLERANCE_RPM;
    }

    private double resolveTargetRPM() {
        if (!Config.isFlywheelEnable) return 0.0;
        if (m_isManual) return m_manualRPM;
        if (Config.targetRPM != 0) return Config.targetRPM; // 測試模式
        return getTargetRPM(AimTarget.getInstance().distance());
    }

    // =====================================================================
    // 4. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        // 重置單例狀態，避免跨 OpMode 殘留
        m_flywheel = null;
        m_writtenTPS = 0.0;
        setTargetRPM(0);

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
    }

    @Override
    public void Loop() {
        if (m_flywheel == null) {
            return;
        }
        double targetTPS = Math.max(0.0, resolveTargetRPM()) / 60.0 * ticksPerRev();
        if (targetTPS > 0.0) {
            // 目標沒變就不送 bus 指令
            if (m_writtenTPS == 0.0 || Math.abs(targetTPS - m_writtenTPS) > VELOCITY_WRITE_EPSILON) {
                m_flywheel.setVelocity(targetTPS);
                m_writtenTPS = targetTPS;
            }
        } else if (m_writtenTPS != 0.0) {
            coast(m_flywheel);
            m_writtenTPS = 0.0;
        }

        if (Debug.isLogCycle()) {
            Debug.Log("current RPM", getCurrentRPM());
        }
    }

    @Override
    public void Stop() {
        if (m_flywheel != null) {
            coast(m_flywheel);
            m_flywheel = null;
        }
        m_writtenTPS = 0.0;
        setTargetRPM(0);
    }

    // =====================================================================
    // 5. 馬達輸出
    // =====================================================================

    /**
     * 斷電讓飛輪自然滑行停下（Test_6 也用這個）
     * ! 只寫 setPower(0) 不夠：RUN_USING_ENCODER 下等於「目標轉速 0」，會全力反轉急煞，FLOAT 不生效
     */
    public static void coast(DcMotorEx motor) {
        motor.setPower(0);
        motor.setMotorDisable(); // 下一次 setVelocity() 會自動重新啟用
    }

    private static double ticksPerRev() {
        return Math.max(1.0, ENCODER_TICKS_PER_REV);
    }

    // =====================================================================
    // 6. 距離 → 轉速查表（線性插值；單位 inch → RPM）
    // ! 超出表格範圍時固定用頭尾的轉速，不會外插
    // ? 49 in 比前後兩點連線高約 110 RPM，是否為量測誤差？
    // =====================================================================

    private static final double[] DIST_TABLE = {36.0, 37.0, 39.0, 42.0, 44.0, 48.0, 49.0, 50.0, 51.0, 61.0};
    private static final double[] RPM_TABLE = {3375.0, 3375.0, 3375.0, 3380.0, 3380.0, 3390.0, 3530.0, 3470.0, 3480.0, 3670.0};

    public static double getTargetRPM(double distanceInch) {
        if (distanceInch <= DIST_TABLE[0]) return RPM_TABLE[0];
        for (int i = 1; i < DIST_TABLE.length; i++) {
            if (distanceInch <= DIST_TABLE[i]) {
                double t = (distanceInch - DIST_TABLE[i - 1]) / (DIST_TABLE[i] - DIST_TABLE[i - 1]);
                return RPM_TABLE[i - 1] + t * (RPM_TABLE[i] - RPM_TABLE[i - 1]);
            }
        }
        return RPM_TABLE[RPM_TABLE.length - 1];
    }
}
