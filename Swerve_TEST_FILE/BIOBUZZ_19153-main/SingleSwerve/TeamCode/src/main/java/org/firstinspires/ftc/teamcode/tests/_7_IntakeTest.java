package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystem.Intake;

/**
 * 測試 7：Intake 雙馬達方向與四種模式確認（支援手把 + FTC 工具箱 Panels 遠端控制）
 */
@Configurable
@TeleOp(name = "Test_7_Intake_Test", group = "Robot Test")
public class _7_IntakeTest extends LinearOpMode {
    private static final double kSingleTestPower = 0.5;

    // Panels 遠端控制欄位：STOP / SINGLE1 / SINGLE2 / IDLE / INTAKE / SHOOT / OUT
    public static String remoteMode = "STOP";

    @Override
    public void runOpMode() {
        TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        remoteMode = "STOP";

        DcMotorEx intake1 = hardwareMap.get(DcMotorEx.class, Config.intake1.name);
        intake1.setDirection(Config.intake1.direction);
        intake1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake1.setPower(0);

        DcMotorEx intake2 = hardwareMap.get(DcMotorEx.class, Config.intake2.name);
        intake2.setDirection(Config.intake2.direction);
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setPower(0);

        telemetry.addLine("準備就緒，按 START 開始測試 Intake");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            String activeMode = (remoteMode != null) ? remoteMode.trim().toUpperCase() : "STOP";

            // 手把按鍵優先覆寫
            if (gamepad1.dpad_up) activeMode = "SINGLE1";
            else if (gamepad1.dpad_down) activeMode = "SINGLE2";
            else if (gamepad1.left_trigger > 0.5) activeMode = Intake.Mode.INTAKE.name();
            else if (gamepad1.right_trigger > 0.5) activeMode = Intake.Mode.SHOOT.name();
            else if (gamepad1.left_bumper) activeMode = Intake.Mode.OUT.name();
            else if (gamepad1.a) activeMode = Intake.Mode.IDLE.name();

            double p1 = 0.0;
            double p2 = 0.0;
            switch (activeMode) {
                case "SINGLE1":
                    p1 = kSingleTestPower;
                    break;
                case "SINGLE2":
                    p2 = kSingleTestPower;
                    break;
                case "INTAKE":
                    p1 = 1.0;
                    p2 = -0.5;
                    break;
                case "SHOOT":
                    p1 = 1.0;
                    p2 = 1.0;
                    break;
                case "OUT":
                    p1 = -1.0;
                    p2 = 0.5;
                    break;
                case "IDLE":
                    p1 = 0.4;
                    p2 = 0.0;
                    break;
                default:
                    activeMode = "STOP";
                    break;
            }

            intake1.setPower(p1);
            intake2.setPower(p2);

            telemetryM.addData("mode", activeMode);
            telemetryM.addData("p1", p1);
            telemetryM.addData("p2", p2);
            telemetryM.addData("dir1", Config.intake1.direction.name());
            telemetryM.addData("dir2", Config.intake2.direction.name());
            telemetryM.update(telemetry);
        }

        remoteMode = "STOP";
        intake1.setPower(0);
        intake2.setPower(0);
    }
}
