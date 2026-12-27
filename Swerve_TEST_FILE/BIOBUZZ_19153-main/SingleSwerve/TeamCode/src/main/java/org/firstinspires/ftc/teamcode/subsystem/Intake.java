package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.config.util.MotorConfig;

/**
 * 進球：intake 1（吸球）+ intake 2（把球送進飛輪）
 *
 * 檔案分區：
 *   1. 單例
 *   2. 模式與功率表
 *   3. 欄位
 *   4. 生命週期
 *   5. 硬體
 */
public class Intake extends OpBehavior {

    // =====================================================================
    // 1. 單例
    // =====================================================================

    private static final Intake m_instance = new Intake();

    static {
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    private Intake() {
    }

    public static Intake getInstance() {
        return m_instance;
    }

    // =====================================================================
    // 2. 模式與功率表（Test_7 也讀這裡，改一處就好）
    // =====================================================================

    public enum Mode {
        //      intake 1, intake 2
        IDLE(0.4, 0.0),
        INTAKE(1.0, -0.5),
        SHOOT(1.0, 1.0),
        OUT(-1.0, 0.5);

        public final double intakePower;
        public final double ctrlPower;

        Mode(double intakePower, double ctrlPower) {
            this.intakePower = intakePower;
            this.ctrlPower = ctrlPower;
        }
    }

    private static Mode mode = Mode.IDLE;

    public static void setMode(Mode mode) {
        Intake.mode = (mode != null) ? mode : Mode.IDLE;
    }

    public static Mode getMode() {
        return mode;
    }

    // =====================================================================
    // 3. 欄位
    // =====================================================================

    private DcMotorEx intake;
    private DcMotorEx intakeCtrl;
    private Mode writtenMode;           // 上次寫進馬達的模式；null = 功率 0
    private boolean hasWritten = false;

    // =====================================================================
    // 4. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        // * 預設吸球，START 後的第一圈才會出力
        // ! 預設值只能設在這裡、不能設在 Start()：
        // ! OpMode.Start() 比子系統 Start() 早跑，自動第一步選的模式會被蓋掉
        mode = Mode.INTAKE;
        hasWritten = false;
        intake = Config.isIntakeEnable ? initMotor(Config.intake1) : null;
        intakeCtrl = Config.isIntakeEnable ? initMotor(Config.intake2) : null;
    }

    @Override
    public void Start() {
    }

    @Override
    public void Loop() {
        // 停用時 activeMode = null → 功率 0
        Mode activeMode = Config.isIntakeEnable ? mode : null;
        if (hasWritten && activeMode == writtenMode) {
            return; // * 模式沒變就不送指令，省下通訊時間
        }
        if (intake != null) intake.setPower(activeMode != null ? activeMode.intakePower : 0.0);
        if (intakeCtrl != null) intakeCtrl.setPower(activeMode != null ? activeMode.ctrlPower : 0.0);
        writtenMode = activeMode;
        hasWritten = true;
    }

    @Override
    public void Stop() {
        if (intake != null) intake.setPower(0);
        if (intakeCtrl != null) intakeCtrl.setPower(0);
        intake = null;
        intakeCtrl = null;
        mode = Mode.IDLE;
    }

    // =====================================================================
    // 5. 硬體
    // =====================================================================

    /** 找不到馬達時回報並回傳 null（該馬達自動略過） */
    private DcMotorEx initMotor(MotorConfig config) {
        DcMotorEx motor = m_object.hardwareMap.tryGet(DcMotorEx.class, config.name);
        if (motor == null) {
            m_object.reportHardwareWarning("Intake", "找不到馬達 \"" + config.name + "\"，已自動略過");
            return null;
        }
        motor.setDirection(config.direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        return motor;
    }
}
