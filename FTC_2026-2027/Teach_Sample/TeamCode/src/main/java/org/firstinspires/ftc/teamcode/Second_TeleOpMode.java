
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp

public class Second_TeleOpMode extends OpMode {
    DcMotor lf,rf,lb,rb,intake,intake2;
    Servo servo;
    double servo_initialPosition = 0.5;
    double servo_targetPosition = servo_initialPosition;
    double servo_step = 0.01;
    double servo_MaxPosition = 0.8;
    double servo_MinPosition = 0.2;

    double forward,rotate,translation;


    @Override
    public void init(){
        init_hardware();
    }


    @Override
    public  void loop(){

        if(gamepad1.aWasPressed()) {
               servo_targetPosition += servo_step;
        } else if (gamepad1.bWasPressed()) {
            servo_targetPosition -= servo_step;
        }

        if(gamepad1.x){
            servo_step += 0.1;
        }else if(gamepad1.y){
            servo_step -= 0.1;
        }

        servo_targetPosition = Math.max(servo_MinPosition, Math.min(servo_MaxPosition, servo_targetPosition));
        servo.setPosition(servo_targetPosition);


        telemetry.addData("forward: ",forward );
        telemetry.addData("rotate: ",rotate);
        telemetry.addData("translation: ", servo.getPosition());

        telemetry.update();

    }

    // * function
    public void init_hardware(){
        lf = hardwareMap.get(DcMotor.class,"lf");
        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lf.setPower(0);

        lb = hardwareMap.get(DcMotor.class,"lf");
        lb.setDirection(DcMotorSimple.Direction.REVERSE);
        lb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lb.setPower(0);

        rf = hardwareMap.get(DcMotor.class,"lf");
        rf.setDirection(DcMotorSimple.Direction.FORWARD);
        rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rf.setPower(0);

        rb = hardwareMap.get(DcMotor.class,"lf");
        rb.setDirection(DcMotorSimple.Direction.FORWARD);
        rb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rb.setPower(0);

        /*intake = hardwareMap.get(DcMotor.class,"intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setPower(0);

        intake2 = hardwareMap.get(DcMotor.class,"intake2");
        intake2.setDirection(DcMotorSimple.Direction.REVERSE);
        intake2.setPower(0);

        servo = hardwareMap.get(Servo.class,"servo");
        servo.setDirection(Servo.Direction.FORWARD);
        servo.setPosition(servo_initialPosition);

         */

    }


}


// * 手把 * 2Driver
// * intake 吸吐 telemetry
// * 絕對座標底盤
// * servo 大小控制
// *