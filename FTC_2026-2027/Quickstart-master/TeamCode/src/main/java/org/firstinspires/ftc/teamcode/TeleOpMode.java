package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "Turret_Test")
public class TeleOpMode extends LinearOpMode {

    // ── 硬體 ──────────────────────────────────────────────────────────
    GoBildaPinpointDriver pinpoint;
    Servo turretServo;


    // ── 瞄準邏輯（使用 TurretAiming.java）────────────────────────────
    TurretAiming aiming = new TurretAiming();

    // ── 設定 ──────────────────────────────────────────────────────────
    static final boolean IS_BLUE         = true;   // 本隊顏色
    static final double  SERVO_CENTER    = 0.5;    // 炮台朝正前方時的位置
    static final double  SERVO_RANGE_DEG = 355.0;  // Servo 物理行程（依型號填）
    static final double  TURRET_LIMIT    = 350.0;  // 炮台允許轉動的最大角度（°）

    @Override
    public void runOpMode() throws InterruptedException {
        init_hardware();
        waitForStart();
        aiming.reset();

        while (opModeIsActive()) {

            // ── Step 1: 讀 Pinpoint 位置 ────────────────────────────
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();

            double rx = pose.getX(DistanceUnit.INCH);
            double ry = pose.getY(DistanceUnit.INCH);
            double rh = pose.getHeading(AngleUnit.DEGREES);

            // ── Step 2: 取 Active Cell 座標（來自 FieldConstants）────
            double[] target = IS_BLUE
                    ? aiming.getActiveBlueCell()   // FieldConstants.BLUE_CELL_A/B
                    : aiming.getActiveRedCell();    // FieldConstants.RED_CELL_A/B

            // ── Step 3: 計算炮台角度（TurretAiming 核心）────────────
            double turretAngle = aiming.calcTurretAngle(
                    rx, ry, rh,
                    target[0], target[1]
            );

            // ── Step 4: 角度 → Servo position ────────────────────────
            // 超出機械限位時 clamp，防止打壞炮台
            double clampedAngle = Math.max(-TURRET_LIMIT,
                    Math.min( TURRET_LIMIT, turretAngle));

            double servoPos = SERVO_CENTER
                    + (clampedAngle / SERVO_RANGE_DEG) * 2.0;

            // 保險 clamp：不讓 Servo 超出 [0.0, 1.0]
            servoPos = Math.max(0.0, Math.min(1.0, servoPos));

            turretServo.setPosition(servoPos);

            // ── Step 5: HIVE TIP 追蹤（手動觸發，後續可改 CV）────────
            if (gamepad1.a) {
                if (IS_BLUE) aiming.onBlueHiveTip();
                else         aiming.onRedHiveTip();
            }

            // 顯示 Pinpoint 位置
            telemetry.addData("Pinpoint", "(%.1f\", %.1f\", %.1f°)",
                    pose.getX(DistanceUnit.INCH),
                    pose.getY(DistanceUnit.INCH),
                    pose.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Robot",     "(%.1f\", %.1f\", %.1f°)", rx, ry, rh);
            telemetry.addData("Target",    "(%.1f\", %.1f\")", target[0], target[1]);
            telemetry.addData("Distance",  "%.1f\"",
                    aiming.distanceTo(rx, ry, target[0], target[1]));
            telemetry.addData("turretAngle", "%.1f°", turretAngle);
            telemetry.addData("servoPos",    "%.3f",  servoPos);
            telemetry.update();
        }
    }

    public void init_hardware() {
        // 初始化硬體
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        turretServo = hardwareMap.get(Servo.class, "turret_servo");

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        // 開機時炮台歸中
        turretServo.setPosition(SERVO_CENTER);
    }
}
