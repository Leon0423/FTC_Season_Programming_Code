package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** 手動（雙砲台）：按鍵與流程都跟單砲台一樣，按住 RT 時兩座都準備好才一起送球 */
// ! @Disabled 不可刪：由 <車名>_Constants 的 opModes 決定哪台車看得到
@TeleOp(name = "Swerve_TeleOp_雙炮", group = "Swerve")
@Disabled
public class Swerve_TeleOp_twoShooter extends Swerve_TeleOp_oneShooter {

    public Swerve_TeleOp_twoShooter() {
        twoShooters = true;
    }
}
