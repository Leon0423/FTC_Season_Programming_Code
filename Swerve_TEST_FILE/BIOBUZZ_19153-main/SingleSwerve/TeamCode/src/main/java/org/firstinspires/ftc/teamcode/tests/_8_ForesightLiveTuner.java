package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.ForesightLiveConfig;

import java.util.Locale;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

/**
 * 測試 8：Foresight 即時調參 OpMode（搭配 FTC 工具箱 foresight-tuner 插件）
 *
 *   用法：
 *     1. 開啟 tools/foresight-tuner/index.html 並連線 Panels (192.168.43.1:8002)
 *     2. 啟動 Test_8_Foresight_LiveTuner（可在網頁一鍵啟動）
 *     3. 在網頁即時調整 ForesightConfig 參數，會立即同步到運行中的 Follower
 *     4. 點選網頁測試模式（HOLD / LINE / STRAFE / TURN90 / RETURN / STOP）即時觀察反應
 *     5. 調好後把數值貼到 pedro/Constants.java 的 foresightConfig（或 mecanumForesightConfig）
 */
@Configurable
@TeleOp(name = "Test_8_Foresight_LiveTuner", group = "Pedro Test")
public class _8_ForesightLiveTuner extends LinearOpMode {

    private static final long PANELS_SEND_INTERVAL_NANOS = 50_000_000L; // 20 Hz

    // Panels 遠端控制欄位：STOP / HOLD / LINE / STRAFE / TURN90 / RETURN
    public static volatile String remoteCommand = "STOP";
    public static volatile double testDistanceIn = 36.0;

    @Override
    public void runOpMode() throws InterruptedException {
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

        Constants.reset(hardwareMap);
        Localizer localizer = Constants.createLocalizer(hardwareMap);
        Drivetrain drivetrain = Constants.createDrivetrain(hardwareMap);
        // * 用獨立的一份設定，調參過程不會改到自動模式用的 Constants.foresightConfig
        ForesightConfig config = new ForesightConfig(ForesightLiveConfig::applyTo);

        Follower follower = new Follower(localizer, drivetrain, new Foresight(config));
        localizer.setPose(Pose.zero());
        localizer.update();

        remoteCommand = "STOP";
        String activeCmd = "STOP";
        Pose targetPose = Pose.zero();
        boolean toggleDir = true;
        long lastPanelsNanos = 0L;
        int syncCount = 0;

        telemetry.addLine("Test_8_Foresight_LiveTuner 就緒，請按 START");
        telemetry.update();

        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();

        while (opModeIsActive()) {
            // 1. 即時同步 Panels 修改的 Foresight 參數
            if (ForesightLiveConfig.syncIfChanged(config)) {
                syncCount++;
            }

            // 2. 處理遠端測試命令切換
            String cmd = remoteCommand == null ? "STOP" : remoteCommand.trim().toUpperCase(Locale.US);
            double dist = Math.max(6.0, Math.min(96.0, testDistanceIn));

            if (!cmd.equals(activeCmd)) {
                activeCmd = cmd;
                toggleDir = true;
                switch (activeCmd) {
                    case "HOLD":
                        targetPose = localizer.pose();
                        follower.hold(targetPose);
                        break;
                    case "LINE": {
                        targetPose = new Pose(dist, 0, 0);
                        Path p = line(Pose.zero(), targetPose).constant(0);
                        follower.follow(p);
                        break;
                    }
                    case "STRAFE": {
                        targetPose = new Pose(0, dist, 0);
                        Path p = line(Pose.zero(), targetPose).constant(0);
                        follower.follow(p);
                        break;
                    }
                    case "CURVE": {
                        targetPose = new Pose(dist, dist, Math.PI / 2.0);
                        Path p = curve(Pose.zero(), new Pose(dist, 0), new Pose(dist, dist)).tangent();
                        follower.follow(p);
                        break;
                    }
                    case "TURN90":
                        targetPose = new Pose(localizer.pose().x(), localizer.pose().y(), Math.PI / 2.0);
                        follower.hold(targetPose);
                        break;
                    case "RETURN":
                        targetPose = Pose.zero();
                        follower.hold(targetPose);
                        break;
                    default:
                        activeCmd = "STOP";
                        targetPose = Pose.zero();
                        drivetrain.stop();
                        break;
                }
            }

            // 3. 執行控制迴圈
            if ("STOP".equals(activeCmd)) {
                localizer.update();
                drivetrain.stop();
            } else {
                follower.update();
                if ("LINE".equals(activeCmd) && follower.atParametricEnd()) {
                    toggleDir = !toggleDir;
                    targetPose = toggleDir ? new Pose(dist, 0, 0) : Pose.zero();
                    Path next = toggleDir
                            ? line(Pose.zero(), new Pose(dist, 0, 0)).constant(0)
                            : line(new Pose(dist, 0, 0), Pose.zero()).constant(0);
                    follower.follow(next);
                } else if ("STRAFE".equals(activeCmd) && follower.atParametricEnd()) {
                    toggleDir = !toggleDir;
                    targetPose = toggleDir ? new Pose(0, dist, 0) : Pose.zero();
                    Path next = toggleDir
                            ? line(Pose.zero(), new Pose(0, dist, 0)).constant(0)
                            : line(new Pose(0, dist, 0), Pose.zero()).constant(0);
                    follower.follow(next);
                } else if ("CURVE".equals(activeCmd) && follower.atParametricEnd()) {
                    toggleDir = !toggleDir;
                    targetPose = toggleDir ? new Pose(dist, dist, Math.PI / 2.0) : new Pose(0, 0, Math.PI);
                    Path next = toggleDir
                            ? curve(Pose.zero(), new Pose(dist, 0), new Pose(dist, dist)).tangent()
                            : curve(new Pose(dist, dist), new Pose(dist, 0), Pose.zero()).tangent();
                    follower.follow(next);
                }
            }

            // 4. 20 Hz 推送遙測到 Panels
            long now = System.nanoTime();
            if (now - lastPanelsNanos >= PANELS_SEND_INTERVAL_NANOS) {
                lastPanelsNanos = now;
                Pose p = localizer.pose();
                double vx = localizer.velocity().toVector2D().x();
                double vy = localizer.velocity().toVector2D().y();
                double omega = localizer.velocity().omega;
                double errX = targetPose.x() - p.x();
                double errY = targetPose.y() - p.y();
                double errDist = Math.hypot(errX, errY);
                double errHeadingDeg = Math.toDegrees(Angle.normalizeSigned(targetPose.heading() - p.heading()));

                panels.addData("cmd", activeCmd);
                panels.addData("x", String.format(Locale.US, "%.2f", p.x()));
                panels.addData("y", String.format(Locale.US, "%.2f", p.y()));
                panels.addData("headingDeg", String.format(Locale.US, "%.1f", Math.toDegrees(p.heading())));
                panels.addData("errX", String.format(Locale.US, "%+.2f", errX));
                panels.addData("errY", String.format(Locale.US, "%+.2f", errY));
                panels.addData("errDist", String.format(Locale.US, "%.2f", errDist));
                panels.addData("errHeadingDeg", String.format(Locale.US, "%+.1f", errHeadingDeg));
                panels.addData("vx", String.format(Locale.US, "%.1f", vx));
                panels.addData("vy", String.format(Locale.US, "%.1f", vy));
                panels.addData("omega", String.format(Locale.US, "%.2f", omega));
                panels.addData("syncCount", syncCount);
                panels.update();

                telemetry.addData("Mode", activeCmd);
                telemetry.addData("Pose", String.format(Locale.US, "(%.1f, %.1f) %.1f°", p.x(), p.y(), Math.toDegrees(p.heading())));
                telemetry.addData("Offset", String.format(Locale.US, "dX=%+.2f dY=%+.2f |d|=%.2f dH=%+.1f°", errX, errY, errDist, errHeadingDeg));
                telemetry.addData("Vel", String.format(Locale.US, "vx=%.1f vy=%.1f ω=%.2f", vx, vy, omega));
                telemetry.addData("Param Syncs", syncCount);
                telemetry.update();
            }
        }

        drivetrain.stop();
    }
}
