package org.firstinspires.ftc.teamcode.Class;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp
public class test extends OpMode {

    // ==============================
    // HARDWARE
    // ==============================

    GoBildaPinpointDriver odo;

    DcMotor rf, rb, lf, lb;
    DcMotor intake, intake2;
    DcMotorEx shooter;

    Servo flower, flower2;

    CRServo turret;
    AnalogInput turretEncoder;

    // ==============================
    // FLOWER
    // ==============================

    double Flower_TargetPosition = 0;

    double Flower_maxangle = 250;
    double Flower_minangle = 130;
    double Flower_MAX_DEGREE = 355;

    String Flower_Status = "UP";

    // ==============================
    // SHOOTER
    // ==============================

    double RPM = 4200;
    double PPR = 28;

    // ==============================
    // TURRET CALIBRATION
    // ==============================

    // Encoder voltage calibration.
    // Replace these with measured values.
    double ENCODER_VOLTAGE_AT_0 = 0.0;
    double ENCODER_VOLTAGE_AT_360 = 3.3;

    // Front direction = 180 degrees
    double TURRET_FRONT_ANGLE = 180.0;

    // Mechanical limits.
    // Example values only. Calibrate on your robot.
    double TURRET_MIN_ANGLE = 2.5;
    double TURRET_MAX_ANGLE = 357.5;

    // ==============================
    // TARGET POSITION (mm)
    // ==============================

    double targetX = 1200;
    double targetY = 600;

    // Field direction calibration.
    // Assumes Pinpoint heading 0 means robot faces +X.
    double FIELD_ANGLE_OFFSET = 0;

    // ==============================
    // PID
    // ==============================

    double kP = 0.01;
    double kI = 0.0;
    double kD = 0.001;

    double integral = 0;
    double lastError = 0;

    double pidOutput = 0;

    double integralLimit = 100;

    ElapsedTime pidTimer = new ElapsedTime();

    // ==============================
    // TURRET ANGLES
    // ==============================

    double turretCurrentAngle = 180;
    double turretTargetAngle = 180;
    double turretError = 0;

    // ==============================
    // INIT
    // ==============================

    @Override
    public void init() {

        // FLOWER
        flower = hardwareMap.get(Servo.class, "flower");
        flower2 = hardwareMap.get(Servo.class, "flower2");

        flower.setDirection(Servo.Direction.REVERSE);
        flower2.setDirection(Servo.Direction.FORWARD);

        flower.setPosition(Flower_minangle / Flower_MAX_DEGREE);
        flower2.setPosition(Flower_minangle / Flower_MAX_DEGREE);

        // TURRET
        turret = hardwareMap.get(CRServo.class, "turret");
        turretEncoder = hardwareMap.get(AnalogInput.class, "turretEncoder");

        turret.setDirection(CRServo.Direction.FORWARD);
        turret.setPower(0);

        // DRIVE
        rf = hardwareMap.get(DcMotor.class, "rf");
        lf = hardwareMap.get(DcMotor.class, "lf");
        rb = hardwareMap.get(DcMotor.class, "rb");
        lb = hardwareMap.get(DcMotor.class, "lb");

        rf.setDirection(DcMotorSimple.Direction.REVERSE);
        rb.setDirection(DcMotorSimple.Direction.REVERSE);
        lf.setDirection(DcMotorSimple.Direction.FORWARD);
        lb.setDirection(DcMotorSimple.Direction.FORWARD);

        // INTAKE
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);

        // SHOOTER
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        // PINPOINT
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");

        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM);

        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );

        odo.resetPosAndIMU();

        pidTimer.reset();

    }

    // ==============================
    // MAIN LOOP
    // ==============================

    @Override
    public void loop() {

        odo.update();

        Pose2D pos = odo.getPosition();

        // DRIVE
        drive(pos);

        // INTAKE
        intakeControl();

        // FLOWER
        if (gamepad1.aWasPressed()) {
            if (Flower_Status.equals("UP")) {
                flower("UP");
            } else {
                flower("DOWN");
            }
        }

        // SHOOTER
        shooterControl();

        // TURRET AUTO AIM
        turretControl(pos);

        // TELEMETRY
        telemetryData(pos);
    }

    // ==============================
    // DRIVE
    // ==============================

    public void drive(Pose2D pos) {

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        if (gamepad1.a) {
            odo.resetPosAndIMU();
        }

        double botHeading = pos.getHeading(AngleUnit.RADIANS);

        double rotx =
                x * Math.cos(-botHeading)
                        - y * Math.sin(-botHeading);

        double roty =
                x * Math.sin(-botHeading)
                        + y * Math.cos(-botHeading);

        rotx *= 1.1;

        double denominator = Math.max(
                Math.abs(roty) + Math.abs(rotx) + Math.abs(rx),
                1
        );

        double lfp = (roty + rotx + rx) / denominator;
        double lbp = (roty - rotx + rx) / denominator;
        double rfp = (roty - rotx - rx) / denominator;
        double rbp = (roty + rotx - rx) / denominator;

        rf.setPower(rfp);
        rb.setPower(rbp);
        lf.setPower(lfp);
        lb.setPower(lbp);
    }

    // ==============================
    // INTAKE
    // ==============================

    public void intakeControl() {

        if (gamepad1.left_bumper) {

            intake.setPower(1);
            intake2.setPower(1);

        } else if (gamepad1.right_bumper) {

            intake.setPower(-1);
            intake2.setPower(-1);

        } else {

            intake.setPower(0);
            intake2.setPower(0);
        }
    }

    // ==============================
    // FLOWER
    // ==============================

    public void flower(String nextStatus) {

        if (nextStatus.equals("UP")) {

            Flower_Status = "DOWN";
            Flower_TargetPosition = Flower_maxangle;

        } else {

            Flower_Status = "UP";
            Flower_TargetPosition = Flower_minangle;
        }

        flower.setPosition(
                Flower_TargetPosition / Flower_MAX_DEGREE
        );

        flower2.setPosition(
                Flower_TargetPosition / Flower_MAX_DEGREE
        );
    }

    // ==============================
    // SHOOTER
    // ==============================

    public void shooterControl() {

        if (gamepad1.xWasPressed()) {

            shooter.setVelocity(RPM * PPR / 60);

        } else if (gamepad1.y) {

            shooter.setVelocity(0);
        }
    }

    // ==============================
    // ANGLE NORMALIZATION
    // ==============================

    public double normalize360(double angle) {

        angle %= 360;

        if (angle < 0) {
            angle += 360;
        }

        return angle;
    }

    public double normalize180(double angle) {

        angle = normalize360(angle);

        if (angle > 180) {
            angle -= 360;
        }

        return angle;
    }

    // ==============================
    // AXON ENCODER
    // ==============================

    public double getTurretAngle() {

        double voltage = turretEncoder.getVoltage();

        double voltageRange = ENCODER_VOLTAGE_AT_360 - ENCODER_VOLTAGE_AT_0;

        if (Math.abs(voltageRange) < 0.001) {
            return turretCurrentAngle;
        }

        double angle = (voltage - ENCODER_VOLTAGE_AT_0) / voltageRange * 360.0;

        return normalize360(angle);
    }

    // ==============================
    // PINPOINT TARGET ANGLE
    // ==============================

    public double getTargetAngle(Pose2D pos) {

        double robotX = pos.getX(DistanceUnit.MM);
        double robotY = pos.getY(DistanceUnit.MM);

        double robotHeading = pos.getHeading(AngleUnit.DEGREES);

        double dx = targetX - robotX;
        double dy = targetY - robotY;

        // Field target direction
        double targetHeading = Math.toDegrees(Math.atan2(dy, dx));

        // Relative to robot front
        double relativeHeading = targetHeading - (robotHeading + FIELD_ANGLE_OFFSET);

        // Encoder front = 180 degrees
        return normalize360(
                TURRET_FRONT_ANGLE + relativeHeading
        );
    }

    // ==============================
    // TURRET PID
    // ==============================

    public void turretControl(Pose2D pos) {

        // Current encoder angle
        turretCurrentAngle = getTurretAngle();

        // Target angle from Pinpoint
        double requestedAngle = getTargetAngle(pos);

        // Limit target angle to mechanical range
        turretTargetAngle = Math.max(TURRET_MIN_ANGLE, Math.min(TURRET_MAX_ANGLE, requestedAngle));

        // Calculate shortest angular error
        turretError = normalize180(turretTargetAngle - turretCurrentAngle);

        // PID time
        double dt = pidTimer.seconds();
        pidTimer.reset();

        if (dt <= 0 || dt > 0.1) {
            dt = 0.02;
        }

        // Integral
        integral += turretError * dt;

        integral = Math.max(
                -integralLimit,
                Math.min(integralLimit, integral)
        );

        // Derivative
        double derivative =
                (turretError - lastError) / dt;

        // PID output
        pidOutput =
                kP * turretError
                        + kI * integral
                        + kD * derivative;

        // Save error
        lastError = turretError;

        // Output limit
        pidOutput = Math.max(
                -0.5,
                Math.min(0.5, pidOutput)
        );

        // Stop when close to target
        if (Math.abs(turretError) < 1.0) {

            pidOutput = 0;

            integral = 0;
            lastError = 0;
        }

        // Mechanical safety
        // Stop if moving farther outside the allowed range.
        if ((turretCurrentAngle <= TURRET_MIN_ANGLE
                && pidOutput < 0)
                ||
                (turretCurrentAngle >= TURRET_MAX_ANGLE
                        && pidOutput > 0)) {

            pidOutput = 0;
        }

        // CRServo control
        // Positive power = left
        // Negative power = right
        turret.setPower(pidOutput);
    }

    // ==============================
    // TELEMETRY
    // ==============================

    public void telemetryData(Pose2D pos) {

        telemetry.addLine("=== PINPOINT ===");

        telemetry.addData(
                "Robot X",
                "%.1f mm",
                pos.getX(DistanceUnit.MM)
        );

        telemetry.addData(
                "Robot Y",
                "%.1f mm",
                pos.getY(DistanceUnit.MM)
        );

        telemetry.addData(
                "Heading",
                "%.2f",
                pos.getHeading(AngleUnit.DEGREES)
        );

        telemetry.addLine("=== TURRET ===");

        telemetry.addData(
                "Encoder Voltage",
                "%.3f V",
                turretEncoder.getVoltage()
        );

        telemetry.addData(
                "Current Angle",
                "%.2f",
                turretCurrentAngle
        );

        telemetry.addData(
                "Target Angle",
                "%.2f",
                turretTargetAngle
        );

        telemetry.addData(
                "Turret Error",
                "%.2f",
                turretError
        );

        telemetry.addData(
                "PID Output",
                "%.3f",
                pidOutput
        );

        telemetry.addData(
                "Target X",
                "%.1f",
                targetX
        );

        telemetry.addData(
                "Target Y",
                "%.1f",
                targetY
        );

        telemetry.addLine("=== SHOOTER ===");

        telemetry.addData(
                "Current RPM",
                "%.0f",
                (shooter.getVelocity() * 60.0) / PPR
        );

        telemetry.addData(
                "Target RPM",
                RPM
        );

        telemetry.addLine("=== INTAKE ===");

        telemetry.addData(
                "Intake",
                intake.getPower()
        );

        telemetry.addData(
                "Intake2",
                intake2.getPower()
        );

        telemetry.addLine("=== FLOWER ===");

        telemetry.addData(
                "Flower Status",
                Flower_Status
        );

        telemetry.update();
    }
}
