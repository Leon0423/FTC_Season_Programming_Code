package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

/**
 * 測試 6b：射球查表專用自由駕駛 + 射球掉速偵測（搭配 tools/shooter-lookup-tuner 插件）
 *
 *   操作（gamepad1，支援實體 DS 與網頁 Driver Station）：
 *     左搖桿        ：場地座標平移（可隨意開到各距離測試）
 *     右搖桿 X      ：車體旋轉（停轉自動鎖定航向）
 *     A (Cross)     ：重設場地座標朝向零點
 *     Y (Triangle)  ：解除航向鎖定
 *     LT > 0.5      ：吸球 (INTAKE)
 *     RT > 0.5      ：射球 (SHOOT)
 *     LB            ：吐球 (OUT)
 *     dpad ↑ / ↓    ：調整目標飛輪轉速 ±50 RPM（按住 RB 微調 ±10 RPM）
 *     B (Circle)    ：開 / 關飛輪
 *     X (Square)    ：觸發網頁插件自動寫入目前「距離 + 轉速 + 掉速數據」
 *     dpad ←        ：重設掉速統計
 */
@Configurable
@TeleOp(name = "Test_6b_Shooter_Lookup", group = "Robot Test")
public class _6b_ShooterLookupTuner extends OpObject {
    private static final long PANELS_SEND_INTERVAL_NANOS = 50_000_000L; // 20 Hz 傳給查表插件
    private static final long SHOT_TIMEOUT_NANOS = 1_500_000_000L;      // 1.5s 逾時結算

    // Panels 可即時修改的參數
    public static double targetRPM = 3400.0;
    public static boolean flywheelEnabled = true;
    public static double dropThresholdRPM = 80.0; // 低於射前轉速超過此值判定進入射球掉速
    public static double recoveryTolRPM = 50.0;   // 回到目標 ±此值內判定回速完成
    public static boolean resetShotStats = false;

    // 駕駛狀態
    private double headingOffset = 0.0;
    private double lockedHeading = 0.0;
    private boolean headingLockEnabled = true;
    private boolean headingLocked = false;

    // 射球掉速偵測狀態（在主迴圈高頻追蹤，不錯過掉速谷底）
    private boolean inShot = false;
    private double baselineRPM = 0.0;
    private double shotPreRPM = 0.0;
    private double shotMinRPM = 0.0;
    private long shotStartNanos = 0L;

    private int shotCount = 0;
    private double lastPreShotRPM = 0.0;
    private double lastMinRPM = 0.0;
    private double lastDropRPM = 0.0;
    private double lastDropPct = 0.0;
    private double lastRecoveryMs = 0.0;
    private double maxDropRPM = 0.0;

    // 寫入觸發計數（手把按 X 時遞增，網頁插件監聽此數值自動寫入一筆查表）
    private int recordSeq = 0;

    private TelemetryManager telemetryM;
    private long lastPanelsNanos = 0L;

    @Override
    public void Init() {
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        resetShotMetrics();
        recordSeq = 0;
        lastPanelsNanos = 0L;
        flywheelEnabled = true;
    }

    @Override
    public void Start() {
        Follower follower = Drivetrain.getInstance().getFollower();
        if (follower != null) {
            if (OpModeStorage.autonomousEndPose != null) {
                follower.setPose(OpModeStorage.autonomousEndPose);
            }
            follower.update();
            double currentHeading = (OpModeStorage.autonomousEndPose != null)
                    ? OpModeStorage.autonomousEndPose.heading()
                    : follower.pose().heading();
            headingOffset = (OpModeStorage.team == OpModeStorage.Team.Blue)
                    ? currentHeading - Math.toRadians(180)
                    : currentHeading;
            lockedHeading = follower.pose().heading();
        }
        headingLockEnabled = true;
        headingLocked = true;
        resetShotMetrics();
    }

    @Override
    public void Loop() {
        // 1. 自由遙控底盤（與 ManualControl 相同操作手感）
        Follower follower = Drivetrain.getInstance().getFollower();
        if (follower != null) {
            double currentHeading = follower.pose().heading();

            if (gamepad1.aWasPressed()) {
                headingOffset = currentHeading;
                lockedHeading = currentHeading;
            }
            if (gamepad1.triangleWasPressed()) {
                headingLockEnabled = false;
            }

            double fwd = Math.abs(gamepad1.left_stick_y) > 0.05 ? -gamepad1.left_stick_y : 0.0;
            double str = Math.abs(gamepad1.left_stick_x) > 0.05 ? -gamepad1.left_stick_x : 0.0;
            double turn = Math.abs(gamepad1.right_stick_x) > 0.08 ? -gamepad1.right_stick_x : 0.0;

            DrivePowers powers = ManualDrive.fieldCentric(fwd, str, turn, currentHeading - headingOffset);
            if (headingLockEnabled) {
                if (Math.abs(turn) > 0.0) {
                    headingLocked = false;
                    lockedHeading = currentHeading;
                } else if (Math.abs(fwd) > 0.0 || Math.abs(str) > 0.0) {
                    if (!headingLocked && Math.abs(follower.velocity().omega) < 0.15) {
                        lockedHeading = currentHeading;
                        headingLocked = true;
                    }
                    if (headingLocked) {
                        powers = ManualDrive.headingLock(follower, Config.teleopHeadingPID, powers, lockedHeading);
                    }
                }
            }
            ManualDrive.driveOrHold(follower, powers);
        }

        // 2. Intake 控制（吸球 / 射球 / 吐球 / 待機）
        if (gamepad1.left_trigger > 0.5) {
            Intake.setMode(Intake.Mode.INTAKE);
        } else if (gamepad1.right_trigger > 0.5) {
            Intake.setMode(Intake.Mode.SHOOT);
        } else if (gamepad1.left_bumper) {
            Intake.setMode(Intake.Mode.OUT);
        } else {
            Intake.setMode(Intake.Mode.IDLE);
        }

        // 3. 飛輪轉速手把即時微調 & 開關
        double step = gamepad1.right_bumper ? 10.0 : 50.0;
        if (gamepad1.dpadUpWasPressed()) {
            targetRPM = Math.min(6000.0, targetRPM + step);
        }
        if (gamepad1.dpadDownWasPressed()) {
            targetRPM = Math.max(0.0, targetRPM - step);
        }
        if (gamepad1.bWasPressed()) {
            flywheelEnabled = !flywheelEnabled;
        }
        if (gamepad1.xWasPressed()) {
            recordSeq++;
        }
        if (gamepad1.dpadLeftWasPressed() || resetShotStats) {
            resetShotStats = false;
            resetShotMetrics();
        }

        double commandedRPM = flywheelEnabled ? Math.max(0.0, targetRPM) : 0.0;
        Flywheel fw = Flywheel.getInstance();
        fw.setTargetRPM(commandedRPM);
        fw.isRegular = true; // 保持手動目標轉速控制（包含 0 RPM 停機），不退回自動查表

        // 4. 高頻射球掉速偵測
        double currentRPM = fw.getCurrentRPM();
        updateShotDropDetector(commandedRPM, currentRPM);

        double dist = AimTarget.getInstance().distance();

        // 5. Driver Station 10 Hz 精簡摘要（避免與 OpObject autoClear=false 衝突重複印行）
        if (Debug.isLogCycle()) {
            Debug.Log("Dist:", String.format("%.1f in", dist),
                    "| Target:", Math.round(commandedRPM),
                    "| Cur:", Math.round(currentRPM));
            Debug.Log("ShotDrop:", String.format("-%.0f RPM (%.1f%%)", lastDropRPM, lastDropPct),
                    "| Rec:", String.format("%.0f ms", lastRecoveryMs),
                    "| Max:", String.format("-%.0f", maxDropRPM),
                    "| #", shotCount);
        }

        // 6. 以 20 Hz 推送 Panels 遙測給射球查表插件
        long now = System.nanoTime();
        if (now - lastPanelsNanos >= PANELS_SEND_INTERVAL_NANOS) {
            lastPanelsNanos = now;
            telemetryM.addData("targetDistance", dist);
            telemetryM.addData("targetRPM", commandedRPM);
            telemetryM.addData("currentRPM", currentRPM);
            telemetryM.addData("errorRPM", commandedRPM - currentRPM);
            telemetryM.addData("turretDeg", Turret.getInstance().getCurrentAngleDeg());
            telemetryM.addData("intakeMode", Intake.getMode().name());
            telemetryM.addData("flywheelEnabled", flywheelEnabled);
            telemetryM.addData("inShot", inShot);
            telemetryM.addData("shotCount", shotCount);
            telemetryM.addData("lastPreShotRPM", lastPreShotRPM);
            telemetryM.addData("lastMinRPM", lastMinRPM);
            telemetryM.addData("lastDropRPM", lastDropRPM);
            telemetryM.addData("lastDropPct", lastDropPct);
            telemetryM.addData("lastRecoveryMs", lastRecoveryMs);
            telemetryM.addData("maxDropRPM", maxDropRPM);
            telemetryM.addData("recordSeq", recordSeq);
            telemetryM.update();
        }
    }

    private void updateShotDropDetector(double commandedRPM, double currentRPM) {
        if (commandedRPM < 500.0) {
            inShot = false;
            baselineRPM = 0.0;
            return;
        }

        long now = System.nanoTime();
        double dropThresh = Math.max(20.0, dropThresholdRPM);
        double recTol = Math.max(10.0, recoveryTolRPM);

        if (!inShot) {
            // 僅在接近目標轉速的穩態區間平滑更新射前基準轉速
            if (Math.abs(currentRPM - commandedRPM) <= Math.max(120.0, dropThresh)) {
                baselineRPM = (baselineRPM <= 1.0) ? currentRPM : (baselineRPM * 0.85 + currentRPM * 0.15);
            } else if (baselineRPM <= 1.0) {
                baselineRPM = commandedRPM;
            }

            double refRPM = Math.max(baselineRPM, commandedRPM - recTol);
            if (refRPM - currentRPM >= dropThresh) {
                inShot = true;
                shotStartNanos = now;
                shotPreRPM = refRPM;
                shotMinRPM = currentRPM;
            }
        } else {
            if (currentRPM < shotMinRPM) {
                shotMinRPM = currentRPM;
            }

            // 動態更新目前掉速數據，方便即時觀察
            double curDrop = Math.max(0.0, shotPreRPM - shotMinRPM);
            lastPreShotRPM = shotPreRPM;
            lastMinRPM = shotMinRPM;
            lastDropRPM = curDrop;
            lastDropPct = (shotPreRPM > 1.0) ? (curDrop / shotPreRPM * 100.0) : 0.0;
            if (curDrop > maxDropRPM) {
                maxDropRPM = curDrop;
            }

            boolean recovered = currentRPM >= (shotPreRPM - recTol);
            boolean timedOut = (now - shotStartNanos) >= SHOT_TIMEOUT_NANOS;
            if (recovered || timedOut) {
                lastRecoveryMs = (now - shotStartNanos) * 1e-6;
                shotCount++;
                inShot = false;
                baselineRPM = currentRPM;
            }
        }
    }

    private void resetShotMetrics() {
        inShot = false;
        baselineRPM = 0.0;
        shotPreRPM = 0.0;
        shotMinRPM = 0.0;
        shotStartNanos = 0L;
        shotCount = 0;
        lastPreShotRPM = 0.0;
        lastMinRPM = 0.0;
        lastDropRPM = 0.0;
        lastDropPct = 0.0;
        lastRecoveryMs = 0.0;
        maxDropRPM = 0.0;
    }

    @Override
    public void Stop() {
        Flywheel.getInstance().setTargetRPM(0.0);
    }
}
