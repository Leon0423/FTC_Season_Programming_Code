package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.config.Config;

public class Intake extends OpBehavior {
    private static final double POWER_WRITE_EPSILON = 1e-4;

    private Intake() {
    }

    private static Intake m_instance;

    static {
        m_instance = new Intake();
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    public static Intake getInstance() {
        return m_instance;
    }

    public enum Mode {
        IDLE, INTAKE, SHOOT, OUT
    }

    private static Mode mode = Mode.IDLE;

    public static void setMode(Mode mode) {
        Intake.mode = (mode != null) ? mode : Mode.IDLE;
    }

    public static Mode getMode() {
        return mode;
    }

    private DcMotorEx intake;
    private DcMotorEx intakeCtrl;
    private double lastIntakePower = Double.NaN;
    private double lastIntakeCtrlPower = Double.NaN;

    @Override
    public void Init() {
        intake = null;
        intakeCtrl = null;
        lastIntakePower = Double.NaN;
        lastIntakeCtrlPower = Double.NaN;
        mode = Mode.IDLE;

        if (!Config.isIntakeEnable) {
            return;
        }
        intake = m_object.hardwareMap.tryGet(DcMotorEx.class, Config.intake1.name);
        if (intake != null) {
            intake.setDirection(Config.intake1.direction);
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intake.setPower(0);
            lastIntakePower = 0.0;
        } else {
            m_object.reportHardwareWarning("Intake", "找不到馬達 \"" + Config.intake1.name + "\"，已自動略過");
        }

        intakeCtrl = m_object.hardwareMap.tryGet(DcMotorEx.class, Config.intake2.name);
        if (intakeCtrl != null) {
            intakeCtrl.setDirection(Config.intake2.direction);
            intakeCtrl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intakeCtrl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intakeCtrl.setPower(0);
            lastIntakeCtrlPower = 0.0;
        } else {
            m_object.reportHardwareWarning("Intake", "找不到馬達 \"" + Config.intake2.name + "\"，已自動略過");
        }
    }

    @Override
    public void Start() {
        mode = Mode.INTAKE;
    }

    @Override
    public void Loop() {
        if (intake == null && intakeCtrl == null) {
            return;
        }

        Mode currentMode = (mode != null) ? mode : Mode.IDLE;
        double intakeP = 0;
        double intakeCtrlP = 0;
        if (Config.isIntakeEnable) {
            switch (currentMode) {
                case IDLE:
                    intakeP = 0.4;
                    intakeCtrlP = 0;
                    break;
                case INTAKE:
                    intakeP = 1;
                    intakeCtrlP = -0.5;
                    break;
                case SHOOT:
                    intakeP = 1;
                    intakeCtrlP = 1;
                    break;
                case OUT:
                    intakeP = -1;
                    intakeCtrlP = 0.5;
                    break;
            }
        }

        // 硬體寫入快取：功率未變化不送指令，減少每圈 USB/RS485 通訊
        if (intake != null && (Double.isNaN(lastIntakePower)
                || Math.abs(intakeP - lastIntakePower) > POWER_WRITE_EPSILON
                || (intakeP == 0.0 && lastIntakePower != 0.0))) {
            intake.setPower(intakeP);
            lastIntakePower = intakeP;
        }
        if (intakeCtrl != null && (Double.isNaN(lastIntakeCtrlPower)
                || Math.abs(intakeCtrlP - lastIntakeCtrlPower) > POWER_WRITE_EPSILON
                || (intakeCtrlP == 0.0 && lastIntakeCtrlPower != 0.0))) {
            intakeCtrl.setPower(intakeCtrlP);
            lastIntakeCtrlPower = intakeCtrlP;
        }
    }

    @Override
    public void Stop() {
        if (intake != null) {
            intake.setPower(0);
            intake = null;
        }
        if (intakeCtrl != null) {
            intakeCtrl.setPower(0);
            intakeCtrl = null;
        }
        lastIntakePower = Double.NaN;
        lastIntakeCtrlPower = Double.NaN;
        mode = Mode.IDLE;
    }
}
