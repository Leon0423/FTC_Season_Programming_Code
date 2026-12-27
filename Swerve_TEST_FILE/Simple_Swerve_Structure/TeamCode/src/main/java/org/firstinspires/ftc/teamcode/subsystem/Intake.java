package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.IntakeConstants;

/**
 * 進球：滾輪（吸球）+ 送球輪（把球送進飛輪）
 *
 * 用法：RegisterBehavior(intake) 之後呼叫 setMode()；預設 OFF，不會自己轉
 *
 * 正負號：吸球時兩顆都是「正轉」（功率為正）。intake 2 裝的方向相反，在 IntakeConstants 設成 REVERSE
 *
 * 檔案分區：
 *   1. 模式與功率表
 *   2. 欄位
 *   3. 命令
 *   4. 生命週期
 *   5. 硬體
 */
public class Intake extends OpBehavior {

    // =====================================================================
    // 1. 模式與功率表
    // =====================================================================

    public enum Mode {
        //     滾輪, 送球輪
        OFF(0.0, 0.0),
        IDLE(0.4, 0.0),       // 慢轉，讓球不會掉出來
        INTAKE(1.0, -0.5),     // 兩顆都正轉：吸球，送球輪同時把球擋在飛輪外面
        // ! 送球輪要跟吸球時相反，球才會進飛輪；寫成正的，射球時反而會把球擋住
        SHOOT(1.0, 1.0),
        OUT(-1.0, -0.5);      // 兩顆都跟吸球相反，把球退出去

        public final double rollerPower;
        public final double feederPower;

        Mode(double rollerPower, double feederPower) {
            this.rollerPower = rollerPower;
            this.feederPower = feederPower;
        }
    }

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private DcMotorEx roller;       // 找不到時是 null，另一顆照常運作
    private DcMotorEx feeder;
    private Mode mode = Mode.OFF;
    private Mode writtenMode;       // 上次寫進馬達的模式；null = 還沒寫過

    // =====================================================================
    // 3. 命令
    // =====================================================================

    /** 切換模式，下一次 Loop() 生效；null 當作 OFF */
    public void setMode(Mode mode) {
        this.mode = mode != null ? mode : Mode.OFF;
    }

    public Mode getMode() {
        return mode;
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
        roller = findMotor(IntakeConstants.kRollerName, IntakeConstants.kRollerDirection);
        feeder = findMotor(IntakeConstants.kFeederName, IntakeConstants.kFeederDirection);
        writtenMode = null;
    }

    @Override
    public void Start() {
    }

    @Override
    public void Loop() {
        if (mode == writtenMode) return;   // * 模式沒變就不送指令，省下通訊時間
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
