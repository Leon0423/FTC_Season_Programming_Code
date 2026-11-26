package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.drivebase.MecanumDrive;
import com.seattlesolvers.solverslib.hardware.RevIMU;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;


@TeleOp(name = "Test_MainTeleOp", group = "Main")
public class Test_MainTeleOp extends LinearOpMode {

    // ===================== 常數 =====================
    // 底盤
    private static final double SUB_DRIVE_SCALE = 0.1;      // 副 Driver 速度倍率
    private static final double STICK_DEADZONE = 0.05;

    // Servo 共通
    private static final double SERVO_RANGE_DEG = 355.0;    // Servo 安裝行程
    private static final double SERVO_STEP = 0.01;          // 每次按鍵的固定微調量

    // Intake
    private static final double INTAKE_POWER = 1.0;

    // 鏟花
    private static final double SHOVEL_MIN_DEG = 130.0;     // 舉高
    private static final double SHOVEL_MAX_DEG = 250.0;     // 放下
    private static final double SHOVEL_MIN_POS = SHOVEL_MIN_DEG / SERVO_RANGE_DEG;
    private static final double SHOVEL_MAX_POS = SHOVEL_MAX_DEG / SERVO_RANGE_DEG;

    // 砲台
    private static final double TURRET_INIT_POS = 0.5;
    private static final double TURRET_MIN_DEG = 0.0;
    private static final double TURRET_MAX_DEG = 340.0;     // 軟體限位
    private static final double TURRET_MIN_POS = TURRET_MIN_DEG / SERVO_RANGE_DEG;
    private static final double TURRET_MAX_POS = TURRET_MAX_DEG / SERVO_RANGE_DEG;

    // 飛輪
    private static final double FLYWHEEL_TARGET_RPM = 4200.0;
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0; // goBILDA 6000rpm 馬達，依實際馬達修改

    // ===================== 硬體 =====================
    private MecanumDrive drive;
    private RevIMU imu;

    private DcMotorEx intakeL, intakeR;
    private Servo shovelL, shovelR;
    private Servo turret;
    private DcMotorEx flywheel;

    // ===================== 狀態 =====================
    private double shovelPos = SHOVEL_MIN_POS;
    private double turretPos = TURRET_INIT_POS;
    private double turretTargetPos = TURRET_INIT_POS;
    private boolean flywheelOn = false;

    // 按鍵邊緣狀態。wasPressed() 只在按鍵由未按變成按下時回傳 true。
    private boolean lastShovelToggle;
    private boolean lastShovelUp;
    private boolean lastShovelDown;
    private boolean lastTurretRight;
    private boolean lastTurretLeft;
    private boolean lastFlywheelOn;
    private boolean lastFlywheelOff;

    @Override
    public void runOpMode() {
        initHardware();

        // init 位置
        applyShovel();
        turret.setPosition(TURRET_INIT_POS);

        telemetry.addLine("Ready");
        telemetry.update();
        waitForStart();

        if (isStopRequested()) {
            stopActuators();
            return;
        }

        // 避免 waitForStart() 前的按鍵狀態被誤判成第一次按下。
        resetButtonStates();

        while (opModeIsActive()) {
            updateDrive();
            updateIntake();
            updateShovel();
            updateTurret();
            updateFlywheel();
            updateTelemetry();
        }

        stopActuators();
    }

    // ===================== 初始化 =====================
    private void initHardware() {
        // 底盤
        MotorEx fl = new MotorEx(hardwareMap, "frontLeft");
        MotorEx fr = new MotorEx(hardwareMap, "frontRight");
        MotorEx bl = new MotorEx(hardwareMap, "backLeft");
        MotorEx br = new MotorEx(hardwareMap, "backRight");
        // 依實際安裝方向調整反轉
        fl.setInverted(false);
        bl.setInverted(false);
        fr.setInverted(true);
        br.setInverted(true);
        fl.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        drive = new MecanumDrive(fl, fr, bl, br);

        imu = new RevIMU(hardwareMap, "imu");
        imu.init();

        // Intake
        intakeL = hardwareMap.get(DcMotorEx.class, "intakeL");
        intakeR = hardwareMap.get(DcMotorEx.class, "intakeR");
        intakeR.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // 鏟花（正反放置，右側反向）
        shovelL = hardwareMap.get(Servo.class, "shovelL");
        shovelR = hardwareMap.get(Servo.class, "shovelR");
        shovelR.setDirection(Servo.Direction.REVERSE);

        // 砲台
        turret = hardwareMap.get(Servo.class, "turret");

        // 飛輪
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    // ===================== 底盤 =====================
    private void updateDrive() {
        double strafe = dz(gamepad1.left_stick_x) + SUB_DRIVE_SCALE * dz(gamepad2.left_stick_x);
        double forward = dz(-gamepad1.left_stick_y) + SUB_DRIVE_SCALE * dz(-gamepad2.left_stick_y);
        double turn = dz(gamepad1.right_stick_x) + SUB_DRIVE_SCALE * dz(gamepad2.right_stick_x);

        strafe = Range.clip(strafe, -1, 1);
        forward = Range.clip(forward, -1, 1);
        turn = Range.clip(turn, -1, 1);

        drive.driveFieldCentric(strafe, forward, turn, imu.getHeading());
    }

    private double dz(double v) {
        return Math.abs(v) < STICK_DEADZONE ? 0 : v;
    }

    // ===================== Intake =====================
    private void updateIntake() {
        double power = 0;
        if (gamepad1.left_bumper) power = INTAKE_POWER;        // 吸
        else if (gamepad1.right_bumper) power = -INTAKE_POWER; // 吐
        intakeL.setPower(power);
        intakeR.setPower(power);
    }

    // ===================== 鏟花 =====================
    private void updateShovel() {
        // Driver 1 A：在舉高與放下兩個端點之間切換。
        if (wasPressed(gamepad1.a, lastShovelToggle)) {
            shovelPos = isNear(shovelPos, SHOVEL_MIN_POS)
                    ? SHOVEL_MAX_POS : SHOVEL_MIN_POS;
        }

        // Driver 2 微調：Y 抬高、A 放下。每次按下只移動固定的 0.01。
        if (wasPressed(gamepad2.y, lastShovelUp)) {
            shovelPos -= SERVO_STEP;
        }
        if (wasPressed(gamepad2.a, lastShovelDown)) {
            shovelPos += SERVO_STEP;
        }

        shovelPos = Range.clip(shovelPos, SHOVEL_MIN_POS, SHOVEL_MAX_POS);
        applyShovel();

        lastShovelToggle = gamepad1.a;
        lastShovelUp = gamepad2.y;
        lastShovelDown = gamepad2.a;
    }

    private void applyShovel() {
        shovelL.setPosition(shovelPos);
        shovelR.setPosition(shovelPos);
    }

    // ===================== 砲台 =====================
    private void updateTurret() {
        // 每次按下只移動固定的 0.01，保留原本的軟體限位。
        if (wasPressed(gamepad2.dpad_right, lastTurretRight)) {
            turretTargetPos += SERVO_STEP; // 順時針
        }
        if (wasPressed(gamepad2.dpad_left, lastTurretLeft)) {
            turretTargetPos -= SERVO_STEP; // 逆時針
        }

        turretTargetPos = Range.clip(turretTargetPos, TURRET_MIN_POS, TURRET_MAX_POS);
        turret.setPosition(turretTargetPos);
        turretPos = turret.getPosition();

        lastTurretRight = gamepad2.dpad_right;
        lastTurretLeft = gamepad2.dpad_left;
    }

    // ===================== 飛輪 =====================
    private void updateFlywheel() {
        if (wasPressed(gamepad1.x, lastFlywheelOn)) flywheelOn = true;
        if (wasPressed(gamepad1.y, lastFlywheelOff)) flywheelOn = false;

        if (flywheelOn) {
            flywheel.setVelocity(rpmToTicksPerSec(FLYWHEEL_TARGET_RPM));
        } else {
            flywheel.setVelocity(0);
        }

        lastFlywheelOn = gamepad1.x;
        lastFlywheelOff = gamepad1.y;
    }

    /** 回傳按鍵是否在這一輪由未按變成按下。 */
    private boolean wasPressed(boolean current, boolean previous) {
        return current && !previous;
    }

    /** 浮點數比較只用來判斷目前是否在端點，不作精密位置判定。 */
    private boolean isNear(double value, double target) {
        return Math.abs(value - target) < SERVO_STEP / 2.0;
    }

    private void resetButtonStates() {
        lastShovelToggle = gamepad1.a;
        lastShovelUp = gamepad2.y;
        lastShovelDown = gamepad2.a;
        lastTurretRight = gamepad2.dpad_right;
        lastTurretLeft = gamepad2.dpad_left;
        lastFlywheelOn = gamepad1.x;
        lastFlywheelOff = gamepad1.y;
    }

    private void stopActuators() {
        flywheel.setVelocity(0);
        intakeL.setPower(0);
        intakeR.setPower(0);
    }

    private double rpmToTicksPerSec(double rpm) {
        return rpm * FLYWHEEL_TICKS_PER_REV / 60.0;
    }

    private double ticksPerSecToRpm(double tps) {
        return tps * 60.0 / FLYWHEEL_TICKS_PER_REV;
    }

    // ===================== Telemetry =====================
    private void updateTelemetry() {
        double intakeRpm = ticksPerSecToRpm(Math.abs(intakeL.getVelocity()));
        double flywheelRpm = ticksPerSecToRpm(Math.abs(flywheel.getVelocity()));
        double flywheelTarget = flywheelOn ? FLYWHEEL_TARGET_RPM : 0;

        telemetry.addLine("=== INTAKE ===");
        telemetry.addData("Motor Speed (RPM)", "%.0f", intakeRpm);

        telemetry.addLine("=== SHOVEL ===");
        telemetry.addData("Logical Position", "%.3f (%.1f deg)", shovelPos, shovelPos * SERVO_RANGE_DEG);
        telemetry.addData("Servo L Position", "%.3f", shovelL.getPosition());
        telemetry.addData("Servo R Position", "%.3f", shovelR.getPosition());

        telemetry.addLine("=== TURRET ===");
        telemetry.addData("Target Position", "%.3f", turretTargetPos);
        telemetry.addData("Current Position", "%.3f", turretPos);
        telemetry.addData("Error", "%.4f", turretTargetPos - turretPos);

        telemetry.addLine("=== FLYWHEEL ===");
        telemetry.addData("Current RPM", "%.0f", flywheelRpm);
        telemetry.addData("Target RPM", "%.0f", flywheelTarget);
        telemetry.addData("Error (RPM)", "%.0f", flywheelTarget - flywheelRpm);

        telemetry.update();
    }
}
