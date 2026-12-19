package org.firstinspires.ftc.teamcode.opmode.util;

import com.pedropathing.math.Pose;

public class OpModeStorage {
    public enum Team {
        Red, Blue
    }

    public static Team team = Team.Blue;
    public static Pose autonomousEndPose = new Pose(0, 0, Math.toRadians(0));
}
