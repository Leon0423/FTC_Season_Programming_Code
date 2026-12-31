package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.IntakeConstants;

/** 進球：滾輪（吸球）+ 送球輪（把球送進飛輪）+ 鏟花 */
public class Intake extends OpBehavior {

    // =====================================================================
    // 1. 模式與功率表
    // =====================================================================

    public enum Mode {
        OFF(0.0, 0.0),
        IDLE(IntakeConstants.kIdleRollerPower, -0.2),        // 慢轉，讓球不會掉出來
        INTAKE(IntakeConstants.kIntakeRollerPower, -0.5),
        // ! 送球輪要跟吸球時相反，球才會進飛輪；寫成正的，射球時反而會把球擋住
        SHOOT(1.0, IntakeConstants.kShootFeederPower),
        OUT(-1.0, -0.5);

        public double rollerPower;
        public double feederPower;

        Mode(double rollerPower, double feederPower) {
            this.rollerPower = rollerPower;
            this.feederPower = feederPower;
        }
    }

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private DcMotorEx roller;
    private DcMotorEx feeder;
    private Mode mode = Mode.OFF;
    private Mode writtenMode;       // 上次寫進馬達的模式
    private Servo rake;             // 鏟花；還沒量位置或找不到時是 null
    private boolean rakeDown = false;

    // =====================================================================
    // 3. 命令
    // =====================================================================

    /** 切換模式，下一次 Loop() 生效 */
    public void setMode(Mode mode) {
        this.mode = mode != null ? mode : Mode.OFF;
    }

    /** 換掉某個模式的功率（範圍 -1 ~ 1），馬上生效 */
    public void setPower(Mode which, double rollerPower, double feederPower) {
        which.rollerPower = rollerPower;
        which.feederPower = feederPower;
        writtenMode = null;
    }

    public Mode getMode() {
        return mode;
    }

    /** 鏟花：true = 放下，false = 收起 */
    public void setRake(boolean down) {
        rakeDown = down;
        if (rake != null) rake.setPosition(down ? IntakeConstants.kRakeDownPosition : IntakeConstants.kRakeUpPosition);
    }

    /** true = 上次的命令是放下（伺服沒有回授，不代表真的到了） */
    public boolean isRakeDown() {
        return rakeDown;
    }

    /** true = 鏟花會動 */
    public boolean hasRake() {
        return rake != null;
    }

    /** true = 找得到送球馬達 */
    public boolean hasFeeder() {
        return feeder != null;
    }

    // =====================================================================
    // 4. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        writtenMode = null;
        rakeDown = false;
        rake = null;
        if (!IntakeConstants.kInstalled) {
            roller = feeder = null;
            return;
        }
        roller = findMotor(IntakeConstants.kRollerName, IntakeConstants.kRollerDirection);
        feeder = findMotor(IntakeConstants.kFeederName, IntakeConstants.kFeederDirection);
        if (Double.isNaN(IntakeConstants.kRakeUpPosition) || Double.isNaN(IntakeConstants.kRakeDownPosition)) return;
        rake = m_object.hardwareMap.tryGet(Servo.class, IntakeConstants.kRakeName);
        if (rake == null) m_object.reportHardwareWarning("Intake", "找不到伺服 \"" + IntakeConstants.kRakeName + "\"，已略過");
    }

    @Override
    public void Start() {
    }

    @Override
    public void Loop() {
        if (mode == writtenMode) return;
        write(mode);
    }

    @Override
    public void Stop() {
        mode = Mode.OFF;
        write(mode);
    }

    // =====================================================================
    // 5. 硬體
    // =====================================================================

    private void write(Mode newMode) {
        if (roller != null) roller.setPower(newMode.rollerPower);
        if (feeder != null) feeder.setPower(newMode.feederPower);
        writtenMode = newMode;
    }

    /** 找不到馬達就顯示警告並回傳 null，不會讓整個 OpMode 當掉 */
    private DcMotorEx findMotor(String name, DcMotorSimple.Direction direction) {
        DcMotorEx motor = m_object.hardwareMap.tryGet(DcMotorEx.class, name);
        if (motor == null) {
            m_object.reportHardwareWarning("Intake", "找不到馬達 \"" + name + "\"，已略過");
            return null;
        }
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        return motor;
    }
}
