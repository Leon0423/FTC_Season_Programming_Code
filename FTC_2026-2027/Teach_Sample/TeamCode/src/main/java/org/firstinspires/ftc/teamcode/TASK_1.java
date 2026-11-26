// ===== 題目 1：夾爪程式 =====
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;


@TeleOp(name = "TASK_1")
public class TASK_1 extends OpMode {

    Servo CLAW_LEFT, CLAW_RIGHT;
    static final double SERVO_RANGE_DEG = 300;
    static final double MIN_ANGLE = 0;
    static final double MAX_ANGLE = SERVO_RANGE_DEG;
    static final double STEP = 1;   // 每次迴圈移動的角度
    static final double INITIAL_ANGLE = 0; // 初始角度
    double targetAngle = INITIAL_ANGLE;

    @Override
    public void init() {
        CLAW_LEFT = hardwareMap.get(Servo.class, "gripL");
        CLAW_RIGHT = hardwareMap.get(Servo.class, "gripR");
        CLAW_RIGHT.setDirection(Servo.Direction.REVERSE);

        CLAW_LEFT.setPosition(INITIAL_ANGLE / SERVO_RANGE_DEG);
        CLAW_RIGHT.setPosition(INITIAL_ANGLE / SERVO_RANGE_DEG);

    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed())   targetAngle += STEP;
        if (gamepad1.dpad_down) targetAngle -= STEP;
        targetAngle = Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, targetAngle));

        double targetPosition = targetAngle / SERVO_RANGE_DEG;
        CLAW_LEFT.setPosition(targetPosition);
        CLAW_RIGHT.setPosition(targetPosition);


        telemetry.addData("目前角度", "%.1f", targetAngle);
        telemetry.addData("最小 / 最大", "%.0f / %.0f", MIN_ANGLE, MAX_ANGLE);
        telemetry.update();
    }
}