package org.firstinspires.ftc.teamcode.Class;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp
public class test extends OpMode {
    GoBildaPinpointDriver odo;
    DcMotor rf ,rb ,lf ,lb;
    DcMotor intake , intake2;
    Servo flower , flower2 , turret;
    DcMotorEx shooter;
    double Flower_TargetPosition = 0;
    double Flower_maxangle = 250;
    double Flower_minangle = 130;
    double Flower_MAX_DEGREE = 355;

    double turret_max_angle = 355;
    double turret_min_angle = 0;
    double turret_Position  = 0;
    double Flower_init_angle = Flower_minangle;
    double RPM = 4200;
    double PPR = 28;
    String Flower_Status = "MIN";

    @Override
    public void init() {
        flower = hardwareMap.get(Servo.class,"flower");
        flower2 = hardwareMap.get(Servo.class,"flower2");
        flower.setDirection(Servo.Direction.REVERSE);
        flower2.setDirection(Servo.Direction.FORWARD);
        flower.setPosition(Flower_init_angle/Flower_MAX_DEGREE);
        flower2.setPosition(Flower_init_angle/Flower_MAX_DEGREE);

        turret = hardwareMap.get(Servo.class,"turret");
        turret.setDirection(Servo.Direction.REVERSE);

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



        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        odo.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );
        odo.resetPosAndIMU();


    }

    @Override
    public void loop() {
        odo.update();
        Pose2D pos = odo.getPosition();
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;
        if (gamepad1.a) {
            odo.resetPosAndIMU();
        }
        double botHeading = pos.getHeading(AngleUnit.DEGREES);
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

        intake();

        shooter();

        if(gamepad1.aWasPressed()){
            if (Flower_Status == "MIN"){
                flowerMax();
            }else if (Flower_Status == "MAX"){
                flowerMin();
            }
        }

        turret();

        telemetry();
    }
    public void telemetry(){
        telemetry.addLine("=== INTAKE ===");
        telemetry.addData("Motor Speed ",intake.getPower());
        telemetry.addData("Motor Speed ",intake2.getPower());

        telemetry.addLine("=== SHOVEL===");
        telemetry.addData("Servo L Position  ","%.2f",flower.getPosition ());
        telemetry.addData("Servo R Position ","%.2f",flower2.getPosition ());

        telemetry.addLine("=== TURRET ===");
        telemetry.addData("Target Position ","%.3f",turret_Position);
        telemetry.addData("Current Position","%.3f",turret.getPosition ());
        telemetry.addData("TURRET ERROR","%.4f",turret_Position - turret.getPosition ());

        telemetry.addLine("=== FLYWHEEL ===");
        telemetry.addData("Current_RPM", (shooter.getVelocity() * 60.0) / PPR);
        telemetry.addData("Target RPM", RPM);
        telemetry.addData("Shooter ERROR","%.0f",RPM - (shooter.getVelocity() * 60.0) / PPR);
        telemetry.update();
    }
    public void intake(){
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
    }

    public void flower(double position){
        flower.setPosition(position/Flower_MAX_DEGREE);
        flower2.setPosition(position/Flower_MAX_DEGREE);
    }

    public void flowerMax(){
        flower(Flower_maxangle);
        Flower_Status = "MIN";
    }

    public void flowerMin(){
        flower(Flower_minangle);
        Flower_Status = "MAX";
    }

    public  void shooter(){
        if (gamepad1.xWasPressed()){
            shooter.setVelocity(RPM*PPR/60);
        } else if (gamepad1.y) {
            shooter.setVelocity(0);
        }
    }
    public void turret(){
        if(gamepad2.dpadRightWasPressed()){
            turret_Position = turret_Position + 0.01;
        }else if(gamepad2.dpadLeftWasPressed()){
            turret_Position = turret_Position - 0.01;
        }

        turret_Position = Math.max((0), Math.min(1, turret_Position));
        turret.setPosition(turret_Position);
    }
}
