
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class Third_TeleOpMode extends OpMode {
    Servo left_servo , right_servo , turret_servo;
    double step = 0.01;
    double Clip_Position = 0;
    double turret_Position = 0;
    double maxPosition = 0.8;
    double minPosition = 0.2;
    double maxangle = 350;
    double minangle = 0;

    @Override
    public void init() {
        turret_servo = hardwareMap.get(Servo.class,"turret");
        clip_init();

    }

    @Override
    public void loop() {
        clip();
        turret();
        telemetry.addData("turret angle:",(turret_Position*350));
        telemetry.update();
    }
    public void clip() {
        if(gamepad1.dpadUpWasPressed()){
            Clip_Position += step;
        }else if (gamepad1.dpadDownWasPressed()) {
            Clip_Position -= step;
        }
        Clip_Position = Math.max(minPosition , Math.min(maxPosition , Clip_Position));
        left_servo.setPosition(Clip_Position);
        right_servo.setPosition(Clip_Position);
    }
    public void clip_init(){
        left_servo = hardwareMap.get(Servo.class,"left_servo");
        left_servo.setDirection(Servo.Direction.FORWARD);
        right_servo = hardwareMap.get(Servo.class,"right_servo");
        right_servo.setDirection(Servo.Direction.REVERSE);
    }
    public void turret(){
        if(gamepad1.xWasPressed()){
            turret_Position += step;
        }else if (gamepad1.yWasPressed()) {
            turret_Position -= step;
        }
        turret_Position = Math.max(minangle/350 , Math.min(maxangle/350 , turret_Position));
        turret_servo.setPosition(turret_Position);
    }

}

/* * ===== TASK1 Gripper =====
   * 使用兩顆 Servo 組成左右夾爪（其中一顆反向安裝）。
   * 以 gamepad dpad_up 使夾爪逐漸張開、dpad_down 使夾爪逐漸閉合。
   * 程式須設定目標角度最大值與最小值常數。
   * Telemetry 須顯示目前爪子角度，並一併顯示最大、最小角度設定值。
   *
   * 延伸: 加入 A 鍵一鍵全開、B 鍵一鍵全閉的預設位置。
   *
   * ===== TASK2 Function =====
   * 將題目 1 的夾爪邏輯改寫為無回傳值（void）函式，例如 openGripper(double angle)、closeGripper()
   * 主迴圈僅保留按鍵判斷與函式呼叫，行為須與題目 1 完全一致。
   *
   * ===== TASK3 Turret =====
   * 以單顆 Servo 實現砲台旋轉，最大角度設定為 350 度
   * 角度與 Servo 位置依比例換算（position = angle / 350）。
   * 控制方式採搖桿或 dpad 漸進調整，需設定 0 至 350 度的範圍保護。
   * Telemetry 顯示目前砲台角度，以及目標砲台角度。
   *
   * ===== TASK4 Field-Centric Control =====
   * 以 IMU 讀取機器人朝向，將搖桿輸入向量依 heading 反向旋轉，實現場地座標控制
   * 無論車頭朝向，推動搖桿方向即對應場地固定方向。
   * 需提供按鍵重置 heading 零點，馬達功率須正規化至 ±1 以內。
   * Telemetry 顯示目前 heading 角度。
 */

