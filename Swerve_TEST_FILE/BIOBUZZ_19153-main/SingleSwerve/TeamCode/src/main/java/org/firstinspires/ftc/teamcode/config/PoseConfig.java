package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.math.Pose;

/** 場地座標設定（單位 in，場地中心為 (0, 0)） */
public class PoseConfig {
    // * 填藍方、y 正側的目標；AimTarget 會自動換成紅方（x 取負）與另一個半場（y 取負）
    // ! (0, 0) 是場地正中央，只是先讓程式能編譯：砲台會瞄準場地中央，飛輪也會用錯的距離算轉速
    // TODO: 填入真正的目標座標
    public static Pose targetPose = new Pose(0, 0);
}
