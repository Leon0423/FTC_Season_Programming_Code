package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.config.PidfGains;

/**
 * 測試 4：Swerve 轉向 PIDF 調適（支援手把 + FTC 工具箱 Swerve 自動／手動 PIDF 插件）
 */
@Configurable
@TeleOp(name = "Test_4_TurnPID", group = "Swerve Test")
public class _4_TurnPidTest extends LinearOpMode {
    private static final double[] kGainSteps = {0.01, 0.01, 0.001, 0.01};
    private static final double kSwingSec = 1.5;
    private static final double kSwingDeg = 90.0;

    // Panels 遠端控制欄位（對齊 FTC 工具箱 Swerve 自動 / 手動調參插件）
    public static int podIndex = TestUtil.kAllIndex; // 0=FL, 1=FR, 2=BL, 3=BR, 4=ALL
    public static double targetDeg = 0.0;
    public static boolean outputEnabled = true;
    public static boolean autoOscillate = false;
    public static boolean openLoopTest = false;
    public static double openLoopPower = 0.0;
    public static boolean perPodPidf = false;

    public static double kP = DriveConstants.kFrontLeftTurnPidf.kP;
    public static double kI = DriveConstants.kFrontLeftTurnPidf.kI;
    public static double kD = DriveConstants.kFrontLeftTurnPidf.kD;
    public static double kF = DriveConstants.kFrontLeftTurnPidf.kF;

    public static double lf_kP = DriveConstants.kFrontLeftTurnPidf.kP;
    public static double lf_kI = DriveConstants.kFrontLeftTurnPidf.kI;
    public static double lf_kD = DriveConstants.kFrontLeftTurnPidf.kD;
    public static double lf_kF = DriveConstants.kFrontLeftTurnPidf.kF;

    public static double rf_kP = DriveConstants.kFrontRightTurnPidf.kP;
    public static double rf_kI = DriveConstants.kFrontRightTurnPidf.kI;
    public static double rf_kD = DriveConstants.kFrontRightTurnPidf.kD;
    public static double rf_kF = DriveConstants.kFrontRightTurnPidf.kF;

    public static double lb_kP = DriveConstants.kBackLeftTurnPidf.kP;
    public static double lb_kI = DriveConstants.kBackLeftTurnPidf.kI;
    public static double lb_kD = DriveConstants.kBackLeftTurnPidf.kD;
    public static double lb_kF = DriveConstants.kBackLeftTurnPidf.kF;

    public static double rb_kP = DriveConstants.kBackRightTurnPidf.kP;
    public static double rb_kI = DriveConstants.kBackRightTurnPidf.kI;
    public static double rb_kD = DriveConstants.kBackRightTurnPidf.kD;
    public static double rb_kF = DriveConstants.kBackRightTurnPidf.kF;

    private final SwerveModule[] modules = new SwerveModule[4];
    private final double[][] appliedGains = new double[4][4];
    private final boolean[] lastButtons = new boolean[11];
    private final ElapsedTime swingTimer = new ElapsedTime();

    private TelemetryManager telemetryM;
    private int gainIndex = 0;

    @Override
    public void runOpMode() {
        TestUtil.enableBulkRead(hardwareMap);
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        for (int i = 0; i < 4; i++) {
            modules[i] = new SwerveModule(hardwareMap, DriveConstants.kAllPods[i]);
            PidfGains g = modules[i].getTurnPidf();
            appliedGains[i] = new double[]{g.kP, g.kI, g.kD, g.kF};
        }
        syncFieldsFromConstants();

        while (opModeInInit()) {
            updateModules();
            showTelemetry();
        }

        swingTimer.reset();
        while (opModeIsActive()) {
            updateModules();
            handleButtons();
            syncPidfFromFields();
            updateAutoSwing();
            applyOutput();
            showTelemetry();
        }
        for (SwerveModule m : modules) m.stop();
    }

    private void syncFieldsFromConstants() {
        podIndex = TestUtil.kAllIndex;
        targetDeg = 0.0;
        outputEnabled = true;
        autoOscillate = false;
        openLoopTest = false;
        openLoopPower = 0.0;
        perPodPidf = false;

        PidfGains fl = DriveConstants.kFrontLeftTurnPidf;
        PidfGains fr = DriveConstants.kFrontRightTurnPidf;
        PidfGains bl = DriveConstants.kBackLeftTurnPidf;
        PidfGains br = DriveConstants.kBackRightTurnPidf;

        kP = fl.kP; kI = fl.kI; kD = fl.kD; kF = fl.kF;
        lf_kP = fl.kP; lf_kI = fl.kI; lf_kD = fl.kD; lf_kF = fl.kF;
        rf_kP = fr.kP; rf_kI = fr.kI; rf_kD = fr.kD; rf_kF = fr.kF;
        lb_kP = bl.kP; lb_kI = bl.kI; lb_kD = bl.kD; lb_kF = bl.kF;
        rb_kP = br.kP; rb_kI = br.kI; rb_kD = br.kD; rb_kF = br.kF;
    }

    private void handleButtons() {
        if (pressed(0, gamepad1.dpad_right)) podIndex = TestUtil.cycle(podIndex, +1);
        if (pressed(1, gamepad1.dpad_left)) podIndex = TestUtil.cycle(podIndex, -1);
        podIndex = Range.clip(podIndex, 0, TestUtil.kAllIndex);

        if (pressed(2, gamepad1.dpad_down)) gainIndex = (gainIndex + 1) % 4;
        if (pressed(3, gamepad1.dpad_up)) gainIndex = (gainIndex + 3) % 4;

        double step = kGainSteps[gainIndex] * (gamepad1.right_trigger > 0.5 ? 10.0 : 1.0);
        if (pressed(4, gamepad1.right_bumper)) adjustGainFromGamepad(+step);
        if (pressed(5, gamepad1.left_bumper)) adjustGainFromGamepad(-step);

        if (pressed(6, gamepad1.a)) targetDeg = 0.0;
        if (pressed(7, gamepad1.b)) targetDeg = 90.0;
        if (pressed(8, gamepad1.y)) targetDeg = 180.0;
        if (pressed(9, gamepad1.x)) targetDeg = -90.0;

        if (pressed(10, gamepad1.start)) {
            autoOscillate = !autoOscillate;
            swingTimer.reset();
        }
    }

    private void adjustGainFromGamepad(double delta) {
        if (gainIndex == 0) kP = Math.max(0.0, kP + delta);
        else if (gainIndex == 1) kI = Math.max(0.0, kI + delta);
        else if (gainIndex == 2) kD = Math.max(0.0, kD + delta);
        else if (gainIndex == 3) kF = Range.clip(kF + delta, 0.0, 1.0);
        perPodPidf = false;
    }

    private void syncPidfFromFields() {
        double[][] desired = perPodPidf
                ? new double[][]{
                        {lf_kP, lf_kI, lf_kD, lf_kF},
                        {rf_kP, rf_kI, rf_kD, rf_kF},
                        {lb_kP, lb_kI, lb_kD, lb_kF},
                        {rb_kP, rb_kI, rb_kD, rb_kF}
                }
                : new double[][]{
                        {kP, kI, kD, kF},
                        {kP, kI, kD, kF},
                        {kP, kI, kD, kF},
                        {kP, kI, kD, kF}
                };

        for (int i = 0; i < 4; i++) {
            double p = Math.max(0.0, desired[i][0]);
            double ii = Math.max(0.0, desired[i][1]);
            double d = Math.max(0.0, desired[i][2]);
            double f = Range.clip(desired[i][3], 0.0, 1.0);
            if (p != appliedGains[i][0] || ii != appliedGains[i][1]
                    || d != appliedGains[i][2] || f != appliedGains[i][3]) {
                appliedGains[i][0] = p;
                appliedGains[i][1] = ii;
                appliedGains[i][2] = d;
                appliedGains[i][3] = f;
                modules[i].setTurnPidf(new PidfGains(p, ii, d, f));
            }
        }
    }

    private void updateAutoSwing() {
        if (!autoOscillate || swingTimer.seconds() < kSwingSec) return;
        swingTimer.reset();
        targetDeg = (Math.abs(targetDeg) < 1e-3) ? kSwingDeg : 0.0;
    }

    private void applyOutput() {
        if (!outputEnabled) {
            for (SwerveModule m : modules) m.stop();
            return;
        }
        if (openLoopTest) {
            double pwr = Range.clip(openLoopPower, -1.0, 1.0);
            for (int i = 0; i < 4; i++) {
                if (TestUtil.isSelected(podIndex, i)) {
                    modules[i].runTurnOpenLoop(pwr);
                } else {
                    modules[i].stop();
                }
            }
            return;
        }
        double targetRad = Math.toRadians(targetDeg);
        for (int i = 0; i < 4; i++) {
            if (TestUtil.isSelected(podIndex, i)) {
                modules[i].runTurnOnly(targetRad);
            } else {
                modules[i].stop();
            }
        }
    }

    private void showTelemetry() {
        telemetryM.addData("targetDeg", targetDeg);
        telemetryM.addData("lf_deg", Math.toDegrees(modules[0].getTurningPosition()));
        telemetryM.addData("rf_deg", Math.toDegrees(modules[1].getTurningPosition()));
        telemetryM.addData("lb_deg", Math.toDegrees(modules[2].getTurningPosition()));
        telemetryM.addData("rb_deg", Math.toDegrees(modules[3].getTurningPosition()));
        telemetryM.addData("lf_pwr", modules[0].getLastTurnPower());
        telemetryM.addData("rf_pwr", modules[1].getLastTurnPower());
        telemetryM.addData("lb_pwr", modules[2].getLastTurnPower());
        telemetryM.addData("rb_pwr", modules[3].getLastTurnPower());
        telemetryM.addData("podIndex", podIndex);
        telemetryM.addData("outputEnabled", outputEnabled);
        telemetryM.addData("openLoopTest", openLoopTest);
        telemetryM.update(telemetry);
    }

    private void updateModules() {
        for (SwerveModule m : modules) m.update();
    }

    private boolean pressed(int id, boolean now) {
        boolean result = now && !lastButtons[id];
        lastButtons[id] = now;
        return result;
    }
}
