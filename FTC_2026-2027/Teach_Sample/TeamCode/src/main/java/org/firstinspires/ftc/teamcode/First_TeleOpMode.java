package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;


@TeleOp(name = "test123", group = "TEST")
public class First_TeleOpMode extends OpMode {

    DcMotorEx shooter;
    Double targetRPM = 5000.0; // Set your target RPM here

    @Override
    public void init() {
        // Initialization code here
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        shooter.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void loop() {
        // TeleOp control code here
        shooter.setVelocity(1000);
        // 目標PRM
        // 現在PRM
        telemetry.addData("Target Velocity", targetRPM*60/28); // Convert RPM to ticks per second
        telemetry.addData("Current Velocity", shooter.getVelocity()); //Current Velocity 2800.32
        telemetry.update();

        if(gamepad1.right_bumper) {
            targetRPM += 100; // Increase target RPM by 100
        } else if (gamepad1.left_bumper) {
            targetRPM -= 100; // Decrease target RPM by 100
        }
    }



}
