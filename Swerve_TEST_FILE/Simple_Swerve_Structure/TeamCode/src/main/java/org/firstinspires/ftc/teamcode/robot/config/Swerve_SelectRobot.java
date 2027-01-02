package org.firstinspires.ftc.teamcode.robot.config;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.IOException;

/**
 * 告訴這顆 Control Hub 它裝在哪一台車上；每台車做一次
 * ! 換成別台時 Robot Controller app 會自己重開，Driver Hub 會斷線幾秒，重新連上後選單才是這台車的
 */
@TeleOp(name = "Swerve_選車", group = "Swerve")
public class Swerve_SelectRobot extends OpMode {

    private int index = 0;
    private String result = "";
    private double restartAtSec = Double.NaN;   // 什麼時候重開 app；NaN = 不用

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
        String name = RobotConfig.kRobots[index].name, saved = RobotConfig.readSelection();
        if (gamepad1.aWasPressed()) {
            try {
                RobotConfig.saveSelection(name);
                boolean same = name.equals(RobotConfig.current.name) && name.equals(saved);
                result = "已存成 " + name + (same ? "" : "，正在重開；10 秒後沒有自己連回來，就手動重開 Robot Controller app");
                restartAtSec = same ? Double.NaN : time + 1.0;   // 留 1 秒讓人看到這行字
                saved = name;
            } catch (IOException e) {
                result = "存不進去：" + e.getMessage();
            }
        }
        telemetry.addData("目前存的", saved == null ? "沒選過" : saved);
        telemetry.addData("要改成", name + "（十字鍵上下換，A 存檔）");
        telemetry.addLine(result);
        if (time >= restartAtSec) {
            restartAtSec = Double.NaN;
            AppUtil.getInstance().restartApp(0);
        }
    }
}
