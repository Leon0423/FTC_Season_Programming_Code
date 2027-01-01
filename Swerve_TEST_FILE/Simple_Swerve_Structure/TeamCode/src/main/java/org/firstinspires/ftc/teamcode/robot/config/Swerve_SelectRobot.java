package org.firstinspires.ftc.teamcode.robot.config;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.IOException;

/** 告訴這顆 Control Hub 它裝在哪一台車上；每台車做一次 */
@TeleOp(name = "Swerve_選車", group = "Swerve")
public class Swerve_SelectRobot extends OpMode {

    private int index = 0;
    private String result = "";

    @Override
    public void init() {
        String saved = RobotConfig.readSelection();
        for (int i = 0; i < RobotConfig.kRobots.length; i++) if (RobotConfig.kRobots[i].name.equals(saved)) index = i;
    }

    @Override
    public void loop() {
        int count = RobotConfig.kRobots.length;
        if (gamepad1.dpadUpWasPressed()) index = (index + count - 1) % count;
        if (gamepad1.dpadDownWasPressed()) index = (index + 1) % count;
        String name = RobotConfig.kRobots[index].name;
        if (gamepad1.aWasPressed()) {
            try {
                RobotConfig.saveSelection(name);
                result = "已存成 " + name + (name.equals(RobotConfig.current.name) ? "" : "：現在重開 Robot Controller app");
            } catch (IOException e) {
                result = "存不進去：" + e.getMessage();
            }
        }
        String saved = RobotConfig.readSelection();
        telemetry.addData("目前存的", saved == null ? "沒選過" : saved);
        telemetry.addData("要改成", name + "（十字鍵上下換，A 存檔）");
        telemetry.addLine(result);
    }
}
