package org.firstinspires.ftc.teamcode.opmode.util;

import com.pedropathing.math.Pose;

/** 跨 OpMode 保留的資料（App 沒有重開就會留著） */
public class OpModeStorage {
    public enum Team {
        Red, Blue
    }

    public static Team team = Team.Blue;

    // * 上一個 OpMode（自動或手動）結束時的位置，下一個 OpMode 從這裡接續
    public static Pose lastPose = new Pose(0, 0, 0);

    /**
     * 駕駛「往前推」對應的場地方向（rad），只跟聯盟有關
     * ! 不可加上目前車頭角度：上一個 OpMode 結束時車頭不是 0° 的話，field-centric 會整個歪掉那個角度
     */
    public static double driverForwardRad() {
        return (team == Team.Blue) ? Math.PI : 0.0;
    }
}
