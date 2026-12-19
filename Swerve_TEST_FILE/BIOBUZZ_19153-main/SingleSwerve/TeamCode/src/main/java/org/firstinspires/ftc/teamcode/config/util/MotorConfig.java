package org.firstinspires.ftc.teamcode.config.util;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class MotorConfig {
    public String name;
    public DcMotorSimple.Direction direction;

    public MotorConfig(String name, DcMotorSimple.Direction direction) {
        this.name = name;
        this.direction = direction;
    }
}
