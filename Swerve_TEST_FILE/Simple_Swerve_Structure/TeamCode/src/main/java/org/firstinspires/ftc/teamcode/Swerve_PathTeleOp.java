package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * 手動（路線修正版）：按鍵、機構、流程都跟 Swerve_TeleOp 一樣，只多了「偏了會自己走回來」
 * ! 修的是「飄」，不會讓反應變快：換方向、起步的速度跟原本一樣
 */
@TeleOp(name = "Swerve_PathTeleOp", group = "Swerve")
public class Swerve_PathTeleOp extends Swerve_TeleOp {

    public Swerve_PathTeleOp() {
        pathCorrection = true;
    }
}
