package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * 手動（路線修正版）：按鍵、機構、流程都跟 Swerve_TeleOp 一樣，只多了「偏了會自己走回來」
 * START 之後按 X 可以隨時開 / 關，一開始是開的；關掉就跟 Swerve_TeleOp 一樣
 *
 * 搖桿往哪推，就從車子現在的位置往那個方向畫一條線；車子被帶偏時會走回線上，同時繼續往前
 * 計算在 JoystickDrive 第 6 區（correctPath）
 * * 原本的 Swerve_TeleOp 沒有變，兩個 OpMode 可以輪流開來比較
 * ! 修的是「飄」，不會讓反應變快：換方向、起步的速度跟原本一樣
 */
@TeleOp(name = "Swerve_PathTeleOp", group = "Swerve")
public class Swerve_PathTeleOp extends Swerve_TeleOp {

    public Swerve_PathTeleOp() {
        pathCorrection = true;
    }
}
