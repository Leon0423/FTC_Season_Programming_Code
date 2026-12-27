package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;

/**
 * 測試 3：Pinpoint（里程計輪方向 + 朝向）
 *
 *   這個 OpMode 不會出力，機器人用手推。
 *   測試時兩個方向都先設 FORWARD，看推的結果決定要不要改成 REVERSED。
 *
 *   用法：
 *     1. INIT → START，機器人靜止
 *     2. B：歸零（位置 + IMU 重新校正，此時不要動）
 *     3. 往「前」推約 30 cm → 得到 xPodDirection
 *     4. 往「左」推約 30 cm → 得到 yPodDirection
 *     5. 原地「逆時針」轉 90° → 朝向應該是 +90°
 *     6. 把畫面上的結果填進 Constants 的 GyroConstants 3-2
 *
 *   ! pod offset（xPodOffset / yPodOffset）這裡不量，請用 Swerve_Tuner 網頁的「里程計裝在哪裡」。
 *
 * 檔案分區：
 *   1. 常數
 *   2. 欄位
 *   3. 主流程 runOpMode
 *   4. Pinpoint 設定
 *   5. Telemetry
 */
@TeleOp(name = "Test_3_Pinpoint", group = "Swerve Test")
public class _3_PinpointTest extends LinearOpMode {

    // =====================================================================
    // 1. 常數
    // =====================================================================

    private static final double kDecideCm = 5.0;   // 單位 cm：位移超過此值才判斷方向

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private GoBildaPinpointDriver pinpoint;
    private boolean lastB = false;

    // =====================================================================
    // 3. 主流程
    // =====================================================================

    @Override
    public void runOpMode() {
        // 3-1 取得 Pinpoint（名稱用 GyroConstants，跟 SwerveSubsystem 一致）
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, GyroConstants.kPinpointName);
        configurePinpoint();

        // 3-2 INIT 和 START 後都能操作
        while (!isStopRequested()) {
            // 3-2-1 B：歸零
            if (gamepad1.b && !lastB) pinpoint.resetPosAndIMU();
            lastB = gamepad1.b;

            // 3-2-2 讀取並顯示
            pinpoint.update();
            showTelemetry();
        }
    }

    // =====================================================================
    // 4. Pinpoint 設定
    // =====================================================================

    private void configurePinpoint() {
        // * 輪型讀 GyroConstants；兩個方向都先用 FORWARD，推的結果是負的就代表要 REVERSED
        // * offset 刻意設 0：這裡只判斷方向，不需要旋轉補償
        pinpoint.setEncoderResolution(GyroConstants.kPinpointPodType);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.setOffsets(0.0, 0.0, DistanceUnit.MM);
        pinpoint.resetPosAndIMU();
    }

    // =====================================================================
    // 5. Telemetry
    // =====================================================================

    private void showTelemetry() {
        double xCm = pinpoint.getPosX(DistanceUnit.CM);
        double yCm = pinpoint.getPosY(DistanceUnit.CM);
        double headingDeg = pinpoint.getHeading(AngleUnit.DEGREES);

        telemetry.addLine("B 歸零 → 推前 → 推左 → 逆時針轉 90°");
        telemetry.addLine("狀態：" + pinpoint.getDeviceStatus());

        // 5-1 目前位置
        telemetry.addLine();
        telemetry.addLine(String.format("前後 X = %.1f cm", xCm));
        telemetry.addLine(String.format("左右 Y = %.1f cm", yCm));
        telemetry.addLine(String.format("朝向 = %.1f°（逆時針為正）", headingDeg));

        // 5-2 要填的值
        telemetry.addLine();
        telemetry.addLine("== 填進 Constants 的 GyroConstants 3-2 ==");
        telemetry.addLine("kPinpointXPodDirection = " + directionText(xCm, "推前"));
        telemetry.addLine("kPinpointYPodDirection = " + directionText(yCm, "推左"));
        telemetry.update();
    }

    /** 位移正 → FORWARD，負 → REVERSED，太小 → 提示再推 */
    private static String directionText(double cm, String hint) {
        if (Math.abs(cm) < kDecideCm) return "（請" + hint + "）";
        return cm > 0 ? "FORWARD" : "REVERSED";
    }
}
