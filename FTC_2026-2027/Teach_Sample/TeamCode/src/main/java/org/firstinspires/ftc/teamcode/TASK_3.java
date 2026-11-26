// ===== 題目 3：Servo 砲台 =====
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "TASK_3")
public class TASK_3 extends OpMode {
    static final double TURRET_MAX_DEG = 350;
    static final double STEP = 1;
    static final double INITIAL_ANGLE = 0;

    private Servo Turret;
    private double Turret_TargetAngle = INITIAL_ANGLE;

    @Override
    public void init() {
        Turret = hardwareMap.get(Servo.class, "Turret");
        setTurretAngle(0);
    }

    @Override
    public void loop() {
        if (gamepad2.dpadRightWasPressed()) setTurretAngle(Turret_TargetAngle + STEP);
        if (gamepad2.dpadLeftWasPressed())  setTurretAngle(Turret_TargetAngle - STEP);

        telemetry.addData("砲台角度", "%.1f", Turret_TargetAngle);

        telemetry.addData("Servo 位置", "%.3f", Turret_TargetAngle / TURRET_MAX_DEG);
        telemetry.update();
    }

    public void setTurretAngle(double angle) {
        Turret_TargetAngle = Math.max(0, Math.min(TURRET_MAX_DEG, angle));
        Turret.setPosition(Turret_TargetAngle / TURRET_MAX_DEG);
    }
}