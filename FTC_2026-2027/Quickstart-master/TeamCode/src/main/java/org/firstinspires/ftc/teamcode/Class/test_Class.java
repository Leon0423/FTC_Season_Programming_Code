package org.firstinspires.ftc.teamcode.Class;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class test_Class extends OpMode {
    IMU imu;
    DcMotor rf ,rb ,lf ,lb;
    DcMotor intake , intake2;
    Servo flower , flower2;
    DcMotorEx shooter;

    Servo turret;
    double Flower_TargetPosition = 0;
    double Flower_maxangle = 250;
    double Flower_minangle = 130;
    double Flower_MAX_DEGREE = 355;
    double Flower_InIt_angle = Flower_minangle;
    double RPM = 4200;
    double PPR = 28;
    String Flower_Status = "MIN";
    double turret_MAX_DEGREE = 355;
    double turret_MIN_DEGREE = 0;
    double turret_INIT_angle = 0.5;
    double turret_Target_angle = turret_INIT_angle;

    @Override
    public void init() {
        flower  = hardwareMap.get(Servo.class,"flower");
        flower2 = hardwareMap.get(Servo.class,"flower2");
        flower .setDirection(Servo.Direction.REVERSE);
        flower2.setDirection(Servo.Direction.FORWARD);
        flower .setPosition(Flower_InIt_angle/Flower_MAX_DEGREE);
        flower2.setPosition(Flower_InIt_angle/Flower_MAX_DEGREE);

        rf = hardwareMap.get(DcMotor.class , "rf");
        lf = hardwareMap.get(DcMotor.class , "lf");
        rb = hardwareMap.get(DcMotor.class , "rb");
        lb = hardwareMap.get(DcMotor.class , "lb");
        rf.setDirection(DcMotorSimple.Direction.REVERSE);
        rb.setDirection(DcMotorSimple.Direction.REVERSE);
        lf.setDirection(DcMotorSimple.Direction.FORWARD);
        lb.setDirection(DcMotorSimple.Direction.FORWARD);

        intake = hardwareMap.get(DcMotor.class,"intake");
        intake2 = hardwareMap.get(DcMotor.class,"intake2");
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);



        imu = hardwareMap.get(IMU.class,"imu");
        IMU.Parameters parameters = new IMU.Parameters(new
                RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(parameters);

        shooter = hardwareMap.get(DcMotorEx.class,"shooter");
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        turret = hardwareMap.get(Servo.class,"turret");
        turret.setDirection(Servo.Direction.FORWARD);
        turret.setPosition(turret_Target_angle/turret_MAX_DEGREE);

    }

    @Override
    public void loop() {
        double y  = -gamepad1.left_stick_y + -gamepad2.left_stick_y * 0.1;
        double x = gamepad1.left_stick_x + gamepad2.left_stick_x * 0.1;
        double rx = gamepad1.right_stick_x + gamepad2.right_stick_x * 0.1;
        if (gamepad1.a){
            imu.resetYaw();
        }
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double rotx = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double roty = x * Math.sin(-botHeading) - y * Math.cos(-botHeading);
        rotx = rotx * 1.1;
        double denominator = Math.max(Math.abs(roty) + Math.abs(rotx) + Math.abs(rx), 1);
        double lfp = (roty + rotx + rx) / denominator;
        double lbp = (roty - rotx + rx) / denominator;
        double rfp = (roty - rotx - rx) / denominator;
        double rbp = (roty + rotx - rx) / denominator;
        rf.setPower(rfp);
        rb.setPower(rbp);
        lf.setPower(lfp);
        lb.setPower(lbp);
        set();

        // turret
        turret_Target_angle = Math.max(turret_MIN_DEGREE, Math.min(turret_MAX_DEGREE, turret_Target_angle));
        if(gamepad1.dpadRightWasPressed()){
            turret_Target_angle += 5;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            turret_Target_angle -= 5;
        }
        turret.setPosition(turret_Target_angle/turret_MAX_DEGREE);



        telemetry.addData("Now_RPM", (shooter.getVelocity() * 60.0) / PPR);
        telemetry.addData("Now_Velocity", shooter.getVelocity());
        telemetry.update();

    }

    private void set(){
        if (gamepad1.left_bumper){
            intake.setPower(1);
            intake2.setPower(1);
        } else if (gamepad1.right_bumper) {
            intake.setPower(-1);
            intake2.setPower(-1);
        }else {
            intake.setPower(0);
            intake2.setPower(0);
        }

        if (gamepad1.x){
            shooter.setVelocity(RPM*PPR/60);
        } else if (gamepad1.y) {
            shooter.setVelocity(0);
        }

        if(gamepad1.aWasPressed()){
            if (Flower_Status == "MIN"){
                Flower_Status ="MAX";
                Flower_TargetPosition = Flower_maxangle;
            }else if (Flower_Status == "MAX"){
                Flower_Status ="MIN";
                Flower_TargetPosition = Flower_minangle;
            }
        }

        flower.setPosition(Flower_TargetPosition/Flower_MAX_DEGREE);
        flower2.setPosition(Flower_TargetPosition/Flower_MAX_DEGREE);
    }

}