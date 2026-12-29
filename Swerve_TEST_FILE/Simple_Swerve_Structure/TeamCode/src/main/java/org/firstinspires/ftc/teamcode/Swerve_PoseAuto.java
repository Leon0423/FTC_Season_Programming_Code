package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.core.PanelsView;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathBuilder;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower.AutoGains;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathSegment;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.SegmentCommand;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 自寫 Swerve 自動
 * ! INIT 時車子要靜止不動（約 1 s）：正在校正 Pinpoint 的 IMU
 * ! 位置全靠 Pinpoint（驅動馬達沒有編碼器），先用「Test_3_Pinpoint」確認方向
 */
@Autonomous(name = "Swerve_PoseAuto", group = "Swerve")
public class Swerve_PoseAuto extends OpObject {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 起點
    // TODO: 換成實際場地起點
    private static final double kStartXInches = 0.0;
    private static final double kStartYInches = 0.0;
    private static final double kStartHeadingDeg = 0.0;     // 單位 deg，範圍 -180 ~ 180，逆時針為正

    // 1-2 每段速度上限（各段也可以自己填；24 in 的短段最高只跑到 ≈ 1.1 m/s）
    private static final double kSegmentSpeedMps = 1.2;

    // 1-3 底盤、路徑
    private SwerveSubsystem swerve;
    private Pose2d startPose;                                  // 單位 m / rad
    private final List<SegmentCommand> commands = new ArrayList<>();
    private double[] pathXY;

    // 1-4 狀態機
    private AutoState state = AutoState.RUN;
    private boolean started;                                   // 按過 START 了嗎
    private int segmentIndex = 0;                              // 目前第幾段（從 0 開始）
    private long waitEndNanos;                                 // 等到這個時間才走下一段
    private boolean wheelsAimed;                               // 等待時輪子是否已經轉好
    private final List<String> results = new ArrayList<>();    // 每段的結果，跑完後整張顯示
    private String imuWarning = "";

    // =====================================================================
    // 2. OpObject 生命週期
    // =====================================================================

    @Override
    public void Init() {
        // 2-1 底盤
        swerve = new SwerveSubsystem(hardwareMap);

        // 2-2 路徑
        AutoGains gains = AutoGains.defaults();
        PathBuilder builder = buildPath(gains);
        startPose = builder.getStartPose();
        List<PathSegment> segments = builder.build();
        commands.addAll(SegmentCommand.createAll(swerve, segments, gains));
        pathXY = PathSegment.outline(segments);

        // 2-3 校正 IMU → 設定起點
        if (!swerve.recalibrateImu()) imuWarning = "! IMU 校正失敗：車子放穩不要動，重新按 INIT";
        swerve.resetOdometry(startPose);
        PanelsView.start();
    }

    @Override
    public void InitLoop() {
        swerve.periodic();
        updateInitTelemetry();
    }

    @Override
    public void Start() {
        // 2-4 再設一次起點，清掉 INIT 後的飄移
        started = true;
        swerve.resetOdometry(startPose);
        state = commands.isEmpty() ? AutoState.DONE : AutoState.RUN;
        resetMaxLoopMs();
    }

    @Override
    public void Loop() {
        swerve.periodic();   // 每圈呼叫一次，而且只呼叫一次
        updateState();
        swerve.savePoseForTeleOp();
        if (Debug.isLogCycle()) updateTelemetry();
    }

    @Override
    public void Stop() {
        PanelsView.stop();
        if (swerve == null) return;
        swerve.stopModules();
        if (!started) return;
        // 2-5 時間到時車子可能還在滑：等它停穩再存最後位置，TeleOp 才接得準
        // ! 最多等 0.4 s：SDK 等超過 0.9 s 會強制重開 App
        // ! 圈數上限不可拿掉：測試用的時鐘在 Stop() 裡不會走，只看時間會卡死
        long endNanos = SwerveModule.nanoClock.getAsLong() + 400_000_000L;
        for (int i = 0; i < 300 && SwerveModule.nanoClock.getAsLong() < endNanos
                && (swerve.getSpeedMps() > 0.03 || Math.abs(swerve.getVelOmegaRadPerSec()) > 0.05); i++) {
            swerve.periodic();
            swerve.savePoseForTeleOp();
        }
    }

    // =====================================================================
    // 3. 路徑設定（在這裡寫路徑）
    // =====================================================================

    // ? 被擋住沒到點時，目前仍會執行那段的動作。放置、夾取這類動作要不要改成「到點才做」？
    // ? 要的話在 action(...) 後面加 .onlyWhenArrived()，例如 .then(action(...).onlyWhenArrived())


    /** 測試路徑 */
    private static PathBuilder buildPath(AutoGains gains) {
        return new PathBuilder(kStartXInches, kStartYInches, kStartHeadingDeg, gains)
                // 3-1 往 +x 24 in，車頭維持 0°
                .line(24.0, 0.0, 0.0, kSegmentSpeedMps)
                .then(action("段 1 到點", 0.0, () -> {
                    // TODO: 到點後的動作（例如手臂、夾爪）
                }))
                // 3-2 往 +y 24 in，車頭維持 0°
                .line(24.0, 24.0, 0.0, kSegmentSpeedMps)
                .then(action("段 2 到點", 0.0, () -> {
                    // TODO: 到點後的動作
                }))
                // 3-3 原地轉到 90°
                .turn(90.0)
                .then(action("段 3 到點", 0.0, () -> {
                    // TODO: 到點後的動作
                }));
    }

    /** 建立動作 */
    private static PathSegment.Action action(String name, double waitSec, Runnable body) {
        return new PathSegment.Action(name, waitSec, body);
    }

    // =====================================================================
    // 4. 狀態機
    // =====================================================================

    private void updateState() {
        // 4-1 不知道車子在哪裡 → 立刻停車，不再繼續
        if (swerve.isPoseLost() && state != AutoState.DONE) state = AutoState.FAULT;

        switch (state) {
            case RUN:
                runSegment();
                break;
            case WAIT:
                waitForNext();
                break;
            case DONE:
            case FAULT:
            default:
                swerve.stopModules();
                break;
        }
    }

    /** 跑目前這段 */
    private void runSegment() {
        SegmentCommand command = commands.get(segmentIndex);
        if (!command.isStarted()) command.initialize();
        command.execute();
        if (!command.isFinished()) return;

        command.end(false);
        results.add(command.segment.label + "：" + command.getResultText());
        double waitSec = command.runEndAction();
        segmentIndex++;
        wheelsAimed = false;
        waitEndNanos = SwerveModule.nanoClock.getAsLong() + (long) (waitSec * 1e9);
        if (segmentIndex >= commands.size()) {
            state = AutoState.DONE;
        } else if (waitSec > 0.0) {
            state = AutoState.WAIT;
        }
    }

    /** 等待動作完成 */
    private void waitForNext() {
        PathSegment next = commands.get(segmentIndex).segment;
        if (!wheelsAimed && !next.isTurn()) {
            wheelsAimed = swerve.aimWheels(next.path.getStartTangentRad());
        } else {
            swerve.stopModules();
        }
        if (SwerveModule.nanoClock.getAsLong() >= waitEndNanos) state = AutoState.RUN;
    }

    // =====================================================================
    // 5. Telemetry
    // =====================================================================

    /** INIT 畫面 */
    private void updateInitTelemetry() {
        telemetry.clear();
        if (!imuWarning.isEmpty()) telemetry.addLine(imuWarning);
        String unsavedPods = swerve.getUnsavedPods();
        // ! 斷線過又接回來也要重按 INIT：Pinpoint 可能重開機了，輪型、方向、IMU 校正都要重做
        telemetry.addLine(swerve.isPoseLost()
                ? "! 先不要按 START：讀不到 Pinpoint 或里程輪，檢查 I2C 線與里程輪線"
                : swerve.isPoseBroken() ? "! 先不要按 START：Pinpoint 斷線過，請重新按 INIT"
                : !unsavedPods.isEmpty() ? "! 先不要按 START：" + unsavedPods + " 還沒存零點，用調參網頁「輪子零點」存"
                : "準備完成，按 START 開始");
        telemetry.addData("起點", "%.1f, %.1f in   %.0f°", DistanceUnit.METER.toInches(startPose.getX()),
                DistanceUnit.METER.toInches(startPose.getY()), Math.toDegrees(startPose.getHeading()));
        for (int i = 0; i < commands.size(); i++) {
            telemetry.addLine(String.format(Locale.US, "  %d. %s", i + 1, commands.get(i).segment.label));
        }
        swerve.addTelemetry(telemetry);
        PanelsView.publish(swerve, 0.0, pathXY);
    }

    /** 主畫面，每秒 10 次 */
    private void updateTelemetry() {
        double targetMps = 0.0;
        if (state == AutoState.RUN) {
            addSegmentLine("行駛中");
            SegmentCommand command = commands.get(segmentIndex);
            if (command.isStarted()) {
                PathFollower follower = command.getFollower();
                targetMps = Math.abs(follower.getPlannedMps());
                telemetry.addData("還差", "%.1f cm   %.1f°", DistanceUnit.METER.toCm(follower.getDistanceToEndMeters()),
                        Math.abs(Math.toDegrees(follower.getHeadingErrorRad())));
                telemetry.addData("這段", "%.1f / %.1f s", follower.getElapsedSec(), follower.getTimeoutSec());
            }
        } else if (state == AutoState.WAIT) {
            addSegmentLine("等上一段的動作完成");
            telemetry.addData("上一段", results.get(results.size() - 1));
        } else {
            telemetry.addLine(state == AutoState.DONE ? "全部完成" : "! 已停車：讀不到 Pinpoint 或里程輪，自動中止");
            for (int i = 0; i < results.size(); i++) {
                telemetry.addLine(String.format(Locale.US, "  %d. %s", i + 1, results.get(i)));
            }
        }
        swerve.addTelemetry(telemetry);
        PanelsView.publish(swerve, targetMps, pathXY);
    }

    private void addSegmentLine(String status) {
        telemetry.addLine(String.format(Locale.US, "第 %d / %d 段：%s｜%s",
                segmentIndex + 1, commands.size(), commands.get(segmentIndex).segment.label, status));
    }

    // =====================================================================
    // 6. 內部類別
    // =====================================================================

    private enum AutoState {
        RUN,     // 跑目前這段
        WAIT,    // 等動作完成
        DONE,    // 全部完成
        FAULT    // 讀不到位置，已停車
    }
}
