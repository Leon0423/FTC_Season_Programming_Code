package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.arch.utils.PIDFController;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.config.util.TurretConfig;

/**
 * 測試 5：Turret 砲台調適（自動依 Config.turretConfig.MODE 切換 Servo / CR 模式）
 *
 *   Servo Mode：
 *     - 在 Panels 修改 servoPosition，或用 gamepad1 dpad ↑/↓（按住 RT 步進 ×5）調整位置
 *     - 找正前方中心點（TURRET_CENTER）、左右限位（MIN_POSITION / MAX_POSITION）與 DIRECTION
 *
 *   CR Mode（AnalogInput 類比絕對編碼器 + 360° 無限制 PIDF）：
 *     1. 按住 RB / LB 手動慢轉，量測 minVolts / maxVolts 與確認 DIRECTION / ENCODER_DIRECTION（Y 重設紀錄）
 *     2. 把砲台轉到正前方，抄下 rawDeg 填進 ENCODER_OFFSET_DEG
 *     3. 按 START（或在 Panels 開啟 enablePidTest）進行閉迴路 PIDF 階躍測試：
 *        A = 0°、B = 90°、X = -90°、dpad ↑ = 180°，即時調整 crKp / crKi / crKd / crKf
 */
@Configurable
@TeleOp(name = "Test_5_Turret_Tuner", group = "Robot Test")
public class _5_TurretTuner extends OpMode {
    // Servo Mode 調適參數（Panels 即時可調）
    public static double servoPosition = Config.turretConfig.TURRET_CENTER;

    // CR Mode 調適參數（Panels 即時可調）
    public static boolean enablePidTest = false;
    public static double manualPower = 0.25;
    public static double manualCommand = 0.0; // -1 ~ 1（Panels 遠端手動旋轉用）
    public static boolean resetVoltageTrigger = false;
    public static double targetDeg = 0.0;
    public static double crKp = Config.turretConfig.CR_KP;
    public static double crKi = Config.turretConfig.CR_KI;
    public static double crKd = Config.turretConfig.CR_KD;
    public static double crKf = Config.turretConfig.CR_KF;
    public static double crDeadbandDeg = Config.turretConfig.CR_DEADBAND_DEG;
    public static double crMaxPower = Config.turretConfig.CR_MAX_POWER;

    private TurretConfig config;
    private TurretConfig.Mode mode;
    private TelemetryManager telemetryM;

    // Servo Mode
    private Servo servo;

    // CR Mode
    private CRServo crServo;
    private AnalogInput encoder;
    private PIDFController pidf;
    private double minVolts = Double.MAX_VALUE;
    private double maxVolts = -Double.MAX_VALUE;

    @Override
    public void init() {
        config = Config.turretConfig;
        mode = Config.getTurretMode();
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        if (mode == TurretConfig.Mode.CR) {
            crServo = hardwareMap.get(CRServo.class, Config.turret.name);
            encoder = hardwareMap.get(AnalogInput.class, config.ENCODER_NAME);
            crServo.setPower(0.0);

            crKp = config.CR_KP;
            crKi = config.CR_KI;
            crKd = config.CR_KD;
            crKf = config.CR_KF;
            crDeadbandDeg = config.CR_DEADBAND_DEG;
            crMaxPower = config.CR_MAX_POWER;
            enablePidTest = false;
            manualCommand = 0.0;
            resetVoltageTrigger = false;
            targetDeg = 0.0;

            pidf = new PIDFController(crKp, crKi, crKd, 0.0);
            pidf.reset();
            resetVoltageRecord();
        } else {
            servo = hardwareMap.get(Servo.class, Config.turret.name);
            servoPosition = Range.clip(config.TURRET_CENTER, 0.0, 1.0);
            servo.setPosition(servoPosition);
        }

        telemetry.addData("Turret Mode", mode);
        telemetry.update();
    }

    @Override
    public void start() {
        if (pidf != null) {
            pidf.reset();
        }
    }

    @Override
    public void loop() {
        if (mode == TurretConfig.Mode.CR) {
            loopCR();
        } else {
            loopServo();
        }
    }

    private void loopServo() {
        double step = (gamepad1.right_trigger > 0.5) ? 0.05 : 0.01;
        if (gamepad1.dpadUpWasPressed()) {
            servoPosition = Range.clip(servoPosition + step, 0.0, 1.0);
        }
        if (gamepad1.dpadDownWasPressed()) {
            servoPosition = Range.clip(servoPosition - step, 0.0, 1.0);
        }

        double clippedPos = Range.clip(servoPosition, 0.0, 1.0);
        servo.setPosition(clippedPos);

        telemetryM.addData("mode", "SERVO");
        telemetryM.addData("servoPosition", clippedPos);
        telemetryM.addData("hint", "dpad ↑/↓ 微調 (RT ×5)，正前方即 TURRET_CENTER");
        telemetryM.update(telemetry);
    }

    private void loopCR() {
        if (gamepad1.yWasPressed() || resetVoltageTrigger) {
            resetVoltageTrigger = false;
            resetVoltageRecord();
        }
        if (gamepad1.startWasPressed()) {
            enablePidTest = !enablePidTest;
            pidf.reset();
        }
        if (gamepad1.aWasPressed()) targetDeg = 0.0;
        if (gamepad1.bWasPressed()) targetDeg = 90.0;
        if (gamepad1.xWasPressed()) targetDeg = -90.0;
        if (gamepad1.dpadUpWasPressed()) targetDeg = 180.0;

        double volts = encoder.getVoltage();
        if (Double.isFinite(volts)) {
            minVolts = Math.min(minVolts, volts);
            maxVolts = Math.max(maxVolts, volts);
        }

        double range = config.ANALOG_MAX_VOLTS - config.ANALOG_MIN_VOLTS;
        double rawDeg = (Double.isFinite(volts) && range > 0.0)
                ? Range.clip((volts - config.ANALOG_MIN_VOLTS) / range, 0.0, 1.0) * 360.0
                : Double.NaN;
        double currentDeg = Double.isFinite(rawDeg)
                ? AngleUnit.normalizeDegrees((rawDeg - config.ENCODER_OFFSET_DEG) * config.ENCODER_DIRECTION)
                : Double.NaN;
        double errorDeg = Double.isFinite(currentDeg)
                ? AngleUnit.normalizeDegrees(targetDeg - currentDeg)
                : Double.NaN;

        double outputPower = 0.0;
        if (gamepad1.right_bumper) {
            pidf.reset();
            outputPower = Range.clip(manualPower * config.DIRECTION, -1.0, 1.0);
        } else if (gamepad1.left_bumper) {
            pidf.reset();
            outputPower = Range.clip(-manualPower * config.DIRECTION, -1.0, 1.0);
        } else if (Math.abs(manualCommand) > 1e-3 && !enablePidTest) {
            pidf.reset();
            outputPower = Range.clip(manualCommand * manualPower * config.DIRECTION, -1.0, 1.0);
        } else if (enablePidTest && Double.isFinite(errorDeg)) {
            if (Math.abs(errorDeg) <= crDeadbandDeg) {
                pidf.reset();
                outputPower = 0.0;
            } else {
                double maxP = Range.clip(Math.abs(crMaxPower), 0.0, 1.0);
                pidf.setCoefficients(crKp, crKi, crKd, 0.0).setOutputRange(-maxP, maxP);
                double pidOut = pidf.calculate(0.0, -errorDeg);
                double ffOut = crKf * Math.signum(errorDeg);
                outputPower = Range.clip((pidOut + ffOut) * config.DIRECTION, -maxP, maxP);
            }
        } else {
            pidf.reset();
            outputPower = 0.0;
        }
        crServo.setPower(outputPower);

        telemetryM.addData("mode", enablePidTest ? "CR (PID TEST)" : "CR (MANUAL)");
        telemetryM.addData("volts", volts);
        telemetryM.addData("minVolts", minVolts <= maxVolts ? minVolts : 0.0);
        telemetryM.addData("maxVolts", minVolts <= maxVolts ? maxVolts : 0.0);
        telemetryM.addData("rawDeg (ENCODER_OFFSET_DEG)", rawDeg);
        telemetryM.addData("currentDeg", currentDeg);
        telemetryM.addData("targetDeg", targetDeg);
        telemetryM.addData("errorDeg", errorDeg);
        telemetryM.addData("power", outputPower);
        telemetryM.addData("hint", "RB/LB 手動轉  Y 重設電壓  START 切 PID  A/B/X/↑ 目標角");
        telemetryM.update(telemetry);
    }

    @Override
    public void stop() {
        if (crServo != null) {
            crServo.setPower(0.0);
        }
    }

    private void resetVoltageRecord() {
        minVolts = Double.MAX_VALUE;
        maxVolts = -Double.MAX_VALUE;
    }
}
