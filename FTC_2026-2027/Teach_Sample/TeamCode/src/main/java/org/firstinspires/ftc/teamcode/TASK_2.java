// ===== 題目 2：函式封裝夾爪 =====
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;


@TeleOp(name = "TASK_2")
public class TASK_2 extends OpMode {

    Servo CLAW_LEFT, CLAW_RIGHT;
    static final double SERVO_RANGE_DEG = 300;
    static final double MIN_ANGLE = 0;
    static final double MAX_ANGLE = SERVO_RANGE_DEG;
    static final double INITIAL_ANGLE = 0;
    static final double STEP = 1;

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
        if (gamepad1.dpadUpWasPressed())   openGripper();
        if (gamepad1.dpadDownWasPressed()) closeGripper();
        updateGripperTelemetry();
    }

    // 範圍限制只在此函式處理
    public void setGripperAngle(double angle) {
        targetAngle = Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, angle));
        double targetPosition = targetAngle / SERVO_RANGE_DEG;
        CLAW_LEFT.setPosition(targetPosition);
        CLAW_RIGHT.setPosition(targetPosition);
    }

    public void openGripper()  { setGripperAngle(targetAngle + STEP); }
    public void closeGripper() { setGripperAngle(targetAngle - STEP); }

    public void updateGripperTelemetry() {
        telemetry.addData("目前角度", "%.1f", targetAngle);
        telemetry.addData("最小 / 最大", "%.0f / %.0f", MIN_ANGLE, MAX_ANGLE);
        telemetry.update();
    }
}