package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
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

@TeleOp(name = "Test_MainTeleOp", group = "Test")
public class Test_MainTeleOp extends OpMode {

    // ===================== Constants =====================
    private static final double SUB_DRIVE_SCALE = 0.1;       // Driver 2 底盤倍率
    private static final double STICK_DEADZONE = 0.05;

    private static final double SERVO_RANGE_DEG = 355.0;
    private static final double SERVO_STEP = 0.01;

    private static final double INTAKE_POWER = 1.0;

    private static final double SHOVEL_MIN_DEG = 130.0;      // 舉高
    private static final double SHOVEL_MAX_DEG = 250.0;      // 放下
    private static final double SHOVEL_MIN_POS = SHOVEL_MIN_DEG / SERVO_RANGE_DEG;
    private static final double SHOVEL_MAX_POS = SHOVEL_MAX_DEG / SERVO_RANGE_DEG;

    private static final double TURRET_INIT_POS = 0.5;
    private static final double TURRET_MIN_DEG = 0.0;
    private static final double TURRET_MAX_DEG = 340.0;      // 軟體限位
    private static final double TURRET_MIN_POS = TURRET_MIN_DEG / SERVO_RANGE_DEG;
    private static final double TURRET_MAX_POS = TURRET_MAX_DEG / SERVO_RANGE_DEG;

    private static final double FLYWHEEL_TARGET_RPM = 4200.0;
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;

    // ===================== Hardware =====================
    private MecanumDrive drive;
    private RevIMU imu;
    private DcMotorEx intakeL;
    private DcMotorEx intakeR;
    private Servo shovelL;
    private Servo shovelR;
    private Servo turret;
    private DcMotorEx flywheel;

    // ===================== State =====================
    private double shovelPos = SHOVEL_MIN_POS;
    private double turretPos = TURRET_INIT_POS;
    private double turretTargetPos = TURRET_INIT_POS;
    private boolean flywheelOn = false;

    @Override
    public void init() {
        initHardware();
        telemetry.addLine("Test_MainTeleOp ready");
        telemetry.addLine("按下 START 後，loop() 才會依照 gamepad 條件驅動機構");
        telemetry.update();
    }

    @Override
    public void start() {
        shovelPos = SHOVEL_MIN_POS;
        turretTargetPos = TURRET_INIT_POS;
        flywheelOn = false;

        updateShovelPosition();
        updateTurretPosition();
        stopIntake();
        stopFlywheel();

        telemetry.addLine("Started");
        telemetry.update();
    }

    @Override
    public void loop() {
        // * ===================== Drive =====================
        double strafe  = dz( gamepad1.left_stick_x ) + SUB_DRIVE_SCALE * dz( gamepad2.left_stick_x );
        double forward = dz(-gamepad1.left_stick_y ) + SUB_DRIVE_SCALE * dz(-gamepad2.left_stick_y );
        double turn    = dz( gamepad1.right_stick_x) + SUB_DRIVE_SCALE * dz( gamepad2.right_stick_x);

        strafe  = Range.clip(strafe, -1.0, 1.0);
        forward = Range.clip(forward, -1.0, 1.0);
        turn    = Range.clip(turn, -1.0, 1.0);
        updateDrive(strafe, forward, turn);

        // * ===================== Intake =====================
        if (gamepad1.left_bumper) {
            runIntakeIn();
        } else if (gamepad1.right_bumper) {
            runIntakeOut();
        } else {
            stopIntake();
        }

        // * ===================== Shovel =====================
        // * gamepad1
        if (gamepad1.aWasPressed()) {
            toggleShovel();
        }
        // * gamepad2
        if (gamepad2.yWasPressed()) {
            raiseShovelOneStep();
        }
        if (gamepad2.aWasPressed()) {
            lowerShovelOneStep();
        }

        // * ===================== Turret =====================
        if (gamepad2.dpadRightWasPressed()) {
            moveTurretRight();
        }
        if (gamepad2.dpadLeftWasPressed()) {
            moveTurretLeft();
        }

        // * ===================== Flywheel =====================
        if (gamepad1.xWasPressed()) {
            turnFlywheelOn();
        } else if (gamepad1.yWasPressed()) {
            turnFlywheelOff();
        }

        if (flywheelOn) {
            runFlywheelAtTargetSpeed();
        } else {
            stopFlywheel();
        }

        updateTelemetry();
    }

    @Override
    public void stop() {
        if (drive != null) {
            drive.stop();
        }
        if (intakeL != null) {
            intakeL.setPower(0.0);
        }
        if (intakeR != null) {
            intakeR.setPower(0.0);
        }
        if (flywheel != null) {
            flywheel.setVelocity(0.0);
        }
    }

    // * ===================== Hardware Initialization =====================
    private void initHardware() {
        MotorEx frontLeft = new MotorEx(hardwareMap, "frontLeft");
        MotorEx frontRight = new MotorEx(hardwareMap, "frontRight");
        MotorEx backLeft = new MotorEx(hardwareMap, "backLeft");
        MotorEx backRight = new MotorEx(hardwareMap, "backRight");

        frontLeft.setInverted(false);
        backLeft.setInverted(false);
        frontRight.setInverted(true);
        backRight.setInverted(true);

        frontLeft.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        drive = new MecanumDrive(frontLeft, frontRight, backLeft, backRight);

        imu = new RevIMU(hardwareMap, "imu");
        imu.init();

        intakeL = hardwareMap.get(DcMotorEx.class, "intakeL");
        intakeR = hardwareMap.get(DcMotorEx.class, "intakeR");
        intakeR.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shovelL = hardwareMap.get(Servo.class, "shovelL");
        shovelR = hardwareMap.get(Servo.class, "shovelR");
        shovelR.setDirection(Servo.Direction.REVERSE);

        turret = hardwareMap.get(Servo.class, "turret");

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    // ===================== Drive Output =====================
    private void updateDrive(double strafe, double forward, double turn) {
        drive.driveFieldCentric(strafe, forward, turn, imu.getHeading());
    }

    private double dz(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }

    // ===================== Intake Output =====================
    private void runIntakeIn() {
        updateIntakePower(INTAKE_POWER);
    }

    private void runIntakeOut() {
        updateIntakePower(-INTAKE_POWER);
    }

    private void stopIntake() {
        updateIntakePower(0.0);
    }

    private void updateIntakePower(double power) {
        intakeL.setPower(power);
        intakeR.setPower(power);
    }

    // ===================== Shovel Output =====================
    private void toggleShovel() {
        shovelPos = isNear(shovelPos, SHOVEL_MIN_POS)
                ? SHOVEL_MAX_POS
                : SHOVEL_MIN_POS;
        updateShovelPosition();
    }

    private void raiseShovelOneStep() {
        shovelPos -= SERVO_STEP;
        updateShovelPosition();
    }

    private void lowerShovelOneStep() {
        shovelPos += SERVO_STEP;
        updateShovelPosition();
    }

    private void updateShovelPosition() {
        shovelPos = Range.clip(shovelPos, SHOVEL_MIN_POS, SHOVEL_MAX_POS);
        shovelL.setPosition(shovelPos);
        shovelR.setPosition(shovelPos);
    }

    // ===================== Turret Output =====================
    private void moveTurretRight() {
        turretTargetPos += SERVO_STEP;
        updateTurretPosition();
    }

    private void moveTurretLeft() {
        turretTargetPos -= SERVO_STEP;
        updateTurretPosition();
    }

    private void updateTurretPosition() {
        turretTargetPos = Range.clip(turretTargetPos, TURRET_MIN_POS, TURRET_MAX_POS);
        turret.setPosition(turretTargetPos);
        turretPos = turret.getPosition();
    }

    // ===================== Flywheel Output =====================
    private void turnFlywheelOn() {
        flywheelOn = true;
        updateFlywheelVelocity(rpmToTicksPerSec(FLYWHEEL_TARGET_RPM));
    }

    private void turnFlywheelOff() {
        flywheelOn = false;
        stopFlywheel();
    }

    private void runFlywheelAtTargetSpeed() {
        updateFlywheelVelocity(rpmToTicksPerSec(FLYWHEEL_TARGET_RPM));
    }

    private void stopFlywheel() {
        updateFlywheelVelocity(0.0);
    }

    private void updateFlywheelVelocity(double ticksPerSecond) {
        flywheel.setVelocity(ticksPerSecond);
    }

    // ===================== Helpers =====================
    private boolean isNear(double value, double target) {
        return Math.abs(value - target) < SERVO_STEP / 2.0;
    }

    // ===================== Telemetry =====================
    private double rpmToTicksPerSec(double rpm) {
        return rpm * FLYWHEEL_TICKS_PER_REV / 60.0;
    }

    private double ticksPerSecToRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / FLYWHEEL_TICKS_PER_REV;
    }

    private void updateTelemetry() {
        double intakeRpm = ticksPerSecToRpm(Math.abs(intakeL.getVelocity()));
        double flywheelRpm = ticksPerSecToRpm(Math.abs(flywheel.getVelocity()));
        double flywheelTarget = flywheelOn ? FLYWHEEL_TARGET_RPM : 0.0;

        telemetry.addLine("=== LOOP CONTROL ===");
        telemetry.addData("Drive input", "strafe %.2f / forward %.2f / turn %.2f",
                dz(gamepad1.left_stick_x)
                        + SUB_DRIVE_SCALE * dz(gamepad2.left_stick_x),
                dz(-gamepad1.left_stick_y)
                        + SUB_DRIVE_SCALE * dz(-gamepad2.left_stick_y),
                dz(gamepad1.right_stick_x)
                        + SUB_DRIVE_SCALE * dz(gamepad2.right_stick_x));
        telemetry.addLine("G1: 左 bumper=吸、右 bumper=吐、A=鏟花切換、X/Y=飛輪開/關");
        telemetry.addLine("G2: Y/A=鏟花微調、D-pad 左/右=砲台微調");

        telemetry.addLine("=== INTAKE ===");
        telemetry.addData("Motor Speed (RPM)", "%.0f", intakeRpm);

        telemetry.addLine("=== SHOVEL ===");
        telemetry.addData("Logical Position", "%.3f (%.1f deg)",
                shovelPos, shovelPos * SERVO_RANGE_DEG);
        telemetry.addData("Servo L Position", "%.3f", shovelL.getPosition());
        telemetry.addData("Servo R Position", "%.3f", shovelR.getPosition());

        telemetry.addLine("=== TURRET ===");
        telemetry.addData("Target Position", "%.3f", turretTargetPos);
        telemetry.addData("Current Position", "%.3f", turretPos);
        telemetry.addData("Error", "%.4f", turretTargetPos - turretPos);

        telemetry.addLine("=== FLYWHEEL ===");
        telemetry.addData("State", flywheelOn ? "ON" : "OFF");
        telemetry.addData("Current RPM", "%.0f", flywheelRpm);
        telemetry.addData("Target RPM", "%.0f", flywheelTarget);
        telemetry.addData("Error (RPM)", "%.0f", flywheelTarget - flywheelRpm);
        telemetry.update();
    }
}
