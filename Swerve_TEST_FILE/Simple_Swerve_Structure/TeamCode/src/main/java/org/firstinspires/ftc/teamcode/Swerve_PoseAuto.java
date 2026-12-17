package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.PoseStorage;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.auto.AutoGains;
import org.firstinspires.ftc.teamcode.Swerve.auto.CurveFollower;
import org.firstinspires.ftc.teamcode.Swerve.auto.FieldSpeeds;
import org.firstinspires.ftc.teamcode.Swerve.auto.PathBuilder;
import org.firstinspires.ftc.teamcode.Swerve.auto.PathSegment;
import org.firstinspires.ftc.teamcode.Swerve.auto.SegmentCommand;

import java.util.ArrayList;
import java.util.List;

/**
 * 自寫 Swerve 自動（不用 Pedro Pathing）
 *
 *   LinearOpMode 狀態機，每段自己呼叫 SegmentCommand 的 initialize() / execute() / isFinished() / end()
 *   每段 = 「速度上限 + 終點位置 + 終點車頭角度」；直線 = DriveToPose，曲線 = CurveFollower
 *   每段到點（停滿 settle，或尾端逾時，或段逾時）→ stopModules() → 做動作 → 等待（可選）→ 下一段
 *   - 段逾時 = 被擋住保護：超過這段的預估時間還沒到點就強制換段（見 AutoConstants.kSegmentTimeoutScale）
 *
 *   座標：Pedro 場地座標（英寸 / deg，逆時針為正，heading 0 = 朝 +x），可直接從 Pedro Visualizer 抄點
 *   - 英寸 / deg → m / rad 只在 PathBuilder 換算一次
 *   - 路徑寫在 4 區 buildPath()，起點寫在 1-1
 *
 *   流程：
 *     init   建 SwerveSubsystem、所有路徑段（曲線取樣、速度表都在這裡算好），設起點
 *     start  resetOdometry(起點)（清掉 init 期間的飄移）→ 第一段
 *     每圈   periodic() → 狀態機 → PoseStorage.save() → telemetry
 *
 * 檔案分區：
 *   1. 欄位：起點、速度（給人改的常數）
 *   2. 欄位：底盤 / 路徑 / 狀態機 / loop 計時
 *   3. 主流程 runOpMode
 *   4. 路徑設定（buildPath：在這裡寫路徑）
 *   5. 狀態機
 *   6. Telemetry
 *   7. 工具方法
 *   8. 內部類別（AutoState、SegmentAction）
 */
// ! 不要同時跑 Pedro 的 Swerve_Autonomous（兩邊都會搶 Pinpoint）；這個 OpMode 只建 SwerveSubsystem
// ! Auto 位置準度完全依賴 Pinpoint（驅動馬達沒裝 encoder），Pinpoint 方向 / offset 要先用 Pedro Pinpoint Tuner 確認
@Autonomous(name = "Swerve_PoseAuto", group = "Swerve")
public class Swerve_PoseAuto extends LinearOpMode {

    // =====================================================================
    // 1. 欄位：起點、速度
    // =====================================================================

    // 1-1 起點（Pedro 場地座標，從 Pedro Visualizer 抄）
    // TODO: 換成實際場地起點
    private static final double kStartXInches = 0.0;        // 單位 in
    private static final double kStartYInches = 0.0;        // 單位 in
    private static final double kStartHeadingDeg = 0.0;     // 單位 deg，範圍 -180 ~ 180，逆時針為正

    // 1-2 每段速度上限（各段也可以各自填不同值）
    // * 這裡固定 1.2 m/s（可達速度 ≈ 2.09 m/s 的 57%）；line() / curve() 不帶速度時才會用 AutoConstants.kDefaultSegmentSpeedMps
    // * 24 in 的短段受加減速限制，實際最高只到 ≈ 1.16 m/s，再調高這個值也不會更快
    // ! 邊走邊轉的段建議 ≤ 可達速度 80%，留輪速給旋轉
    private static final double kSegmentSpeedMps = 1.2;     // 單位 m/s

    // =====================================================================
    // 2. 欄位：底盤 / 路徑 / 狀態機 / loop 計時
    // =====================================================================

    // 2-1 底盤、路徑
    private SwerveSubsystem swerve;
    private Pose2d startPose;                                  // 起點（m, rad）
    private final List<SegmentCommand> commands = new ArrayList<>();

    // 2-2 狀態機
    private AutoState state = AutoState.RUN_SEGMENT;
    private int segmentIndex = 0;                              // 目前第幾段（從 0 開始）
    private final ElapsedTime actionTimer = new ElapsedTime(); // 動作做完後的等待計時
    private double actionWaitSec = 0.0;                        // 這段動作做完後要等多久，單位 s

    // 2-3 loop 計時
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0.0;                               // 單位 ms：這一圈花的時間
    private double loopMaxMs = 0.0;                            // 單位 ms：start 後最慢的一圈

    // =====================================================================
    // 3. 主流程
    // =====================================================================

    @Override
    public void runOpMode() throws InterruptedException {
        // 3-1 建底盤（PoseStorage 的舊值會在這裡被用掉）
        swerve = new SwerveSubsystem(hardwareMap);

        try {
            // 3-2 所有路徑段（曲線取樣表、速度表都在 init 算好）
            AutoGains gains = AutoGains.defaults();
            PathBuilder builder = buildPath(gains);
            startPose = builder.getStartPose();
            for (PathSegment segment : builder.build()) {
                commands.add(new SegmentCommand(swerve, segment, gains));
            }

            // 3-3 init 時先設一次起點（init 畫面就能看到起點位置）
            swerve.resetOdometry(startPose);
            while (opModeInInit()) {
                swerve.periodic();
                updateInitTelemetry();
            }
            if (isStopRequested()) {
                return;  // finally 會停車
            }

            // 3-4 start：再重設一次起點，清掉 init 期間的飄移
            swerve.resetOdometry(startPose);
            state = commands.isEmpty() ? AutoState.DONE : AutoState.RUN_SEGMENT;
            loopTimer.reset();

            // 3-5 主迴圈（Auto 完成後也留在這裡顯示 telemetry，直到按 STOP）
            while (opModeIsActive()) {
                updateLoopTime();
                swerve.periodic();          // ! 每圈自己呼叫，而且只呼叫一次
                updateStateMachine();
                PoseStorage.save(swerve.getPose());
                updateTelemetry();
            }
        } finally {
            // 3-6 所有離開路徑（STOP、時間到、例外）都要停車
            swerve.stopModules();
        }
    }

    // =====================================================================
    // 4. 路徑設定（在這裡寫路徑）
    // =====================================================================

    /**
     * 路徑：每段 = 終點 (x, y in)、終點車頭角度 (deg)、速度上限 (m/s)；起點 = 上一段終點
     *   - 預設路徑 = 計畫「驗證 8」的 Pedro 座標確認：
     *     起點 (0, 0, 0°) → 往 +x 24 in → 往 +y 24 in → 原地轉到 90°，方向要跟 Visualizer 畫面一致
     *   - then(action(名稱, 等待秒數, 動作))：到點、停車後執行動作，再等待指定秒數才換下一段
     */
    private static PathBuilder buildPath(AutoGains gains) {
        return new PathBuilder(kStartXInches, kStartYInches, kStartHeadingDeg, gains)
                // 4-1 往 +x 24 in，車頭維持 0°
                .line(24.0, 0.0, 0.0, kSegmentSpeedMps)
                .then(action("段 1 到點", 0.0, () -> {
                    // TODO: 到點後的動作（例如手臂、夾爪）
                }))
                // 4-2 往 +y 24 in，車頭維持 0°
                .line(24.0, 24.0, 0.0, kSegmentSpeedMps)
                .then(action("段 2 到點", 0.0, () -> {
                    // TODO: 到點後的動作
                }))
                // 4-3 原地轉到 90°
                .line(24.0, 24.0, 90.0, kSegmentSpeedMps)
                .then(action("段 3 到點", 0.0, () -> {
                    // TODO: 到點後的動作
                }));

        // * 曲線範例（從 Pedro Visualizer 抄點，見計畫 2-4），要用時接在上面的 .then(...) 後面：
        //   Visualizer 匯出：new BezierCurve(new Pose(24, 24), new Pose(48, 24), new Pose(48, 48))
        //   1. 起點 Pose(24, 24) 不抄（自動接上一段終點）
        //   2. 中間的 Pose 照順序抄成控制點：{{48.0, 24.0}}（可以有多個）
        //   3. 最後一個 Pose 抄成終點：48.0, 48.0
        //   4. 車頭角度抄該段 heading interpolation 的「終點角度」（deg）；tangential 不支援
        //   5. 速度 Visualizer 沒有，自己填；BezierLine 抄成 line()
        //
        // .curve(new double[][]{{48.0, 24.0}}, 48.0, 48.0, 180.0, 0.4)
        // .then(action("曲線到點", 0.5, () -> {
        //     // 到點後的動作
        // }))
    }

    /**
     * 建立一段的動作
     *
     * @param name    telemetry 顯示的名稱
     * @param waitSec 動作執行完後等待的時間，單位 s（0 = 不等，直接下一段）
     * @param body    動作內容（在 stopModules() 之後執行）
     */
    private static SegmentAction action(String name, double waitSec, Runnable body) {
        return new SegmentAction(name, waitSec, body);
    }

    // =====================================================================
    // 5. 狀態機
    // =====================================================================

    private void updateStateMachine() {
        switch (state) {
            case RUN_SEGMENT:
                updateSegment();
                break;
            case ACTION_WAIT:
                updateActionWait();
                break;
            case DONE:
            default:
                // * 完成後每圈都停車，留在迴圈裡顯示 telemetry
                swerve.stopModules();
                break;
        }
    }

    /** RUN_SEGMENT：跑目前這段的 Command */
    private void updateSegment() {
        SegmentCommand command = commands.get(segmentIndex);

        // 5-1 這段第一圈：initialize（設目標、dt 計時）
        if (!command.isStarted()) {
            command.initialize();
        }

        // 5-2 算速度 → drive()
        command.execute();
        if (!command.isFinished()) {
            return;
        }

        // 5-3 到點（含段逾時）：停車 → 執行動作 → 進入等待
        // * 段逾時（沒到點，可能被擋住）時一樣執行這段的動作，再換下一段
        // ! 動作執行時不會呼叫 periodic()，不要在動作裡阻塞太久；要等待請用 action() 的 waitSec
        command.end(false);
        Runnable segmentAction = command.segment.action;
        actionWaitSec = 0.0;
        if (segmentAction != null) {
            segmentAction.run();
            if (segmentAction instanceof SegmentAction) {
                actionWaitSec = ((SegmentAction) segmentAction).waitSec;
            }
        }
        actionTimer.reset();
        state = AutoState.ACTION_WAIT;
    }

    /** ACTION_WAIT：動作做完後等待指定秒數，再換下一段 */
    private void updateActionWait() {
        swerve.stopModules();
        if (actionTimer.seconds() < actionWaitSec) {
            return;
        }
        segmentIndex++;
        state = segmentIndex >= commands.size() ? AutoState.DONE : AutoState.RUN_SEGMENT;
    }

    // =====================================================================
    // 6. Telemetry
    // =====================================================================

    /** init 迴圈的畫面 */
    private void updateInitTelemetry() {
        telemetry.addLine("! 不要同時跑 Pedro 的 Swerve_Autonomous（會搶 Pinpoint）");
        telemetry.addData("起點", formatPose(startPose));
        telemetry.addData("目前", formatPose(swerve.getPose()));
        telemetry.addData("路徑", "%d 段", commands.size());
        for (SegmentCommand command : commands) {
            telemetry.addLine("  " + command.segment.label);
        }
        swerve.addTelemetry(telemetry);
        telemetry.update();
    }

    /** 主迴圈的畫面 */
    private void updateTelemetry() {
        // 6-1 狀態、目前這段
        telemetry.addData("狀態", getStateText());
        if (state != AutoState.DONE) {
            addSegmentTelemetry(commands.get(segmentIndex));
        }

        // 6-2 位置、loop 時間
        telemetry.addData("目前", formatPose(swerve.getPose()));
        telemetry.addData("Loop", "%.1f ms（%.0f Hz）  最慢 %.1f ms",
                loopMs, loopMs > 0 ? 1000.0 / loopMs : 0.0, loopMaxMs);
        swerve.addTelemetry(telemetry);
        telemetry.update();
    }

    /** 目前這段的目標、誤差、輸出、曲線進度 */
    private void addSegmentTelemetry(SegmentCommand command) {
        // 6-3 第幾段、目標
        telemetry.addData("段", "%d / %d：%s", segmentIndex + 1, commands.size(), command.segment.label);
        telemetry.addData("目標", formatPose(command.segment.targetPose));

        // 6-4 誤差（cm / deg 顯示）
        telemetry.addData("誤差", "距離 %.1f cm，朝向 %.1f°",
                DistanceUnit.METER.toCm(command.getDistanceErrorMeters()),
                Math.toDegrees(command.getHeadingErrorRad()));

        // 6-5 到點後顯示是「停穩」還是「逾時」；跑路徑中顯示計時
        if (state == AutoState.ACTION_WAIT) {
            String arrivedText;
            if (command.endedBySegmentTimeout()) {
                arrivedText = "! 段逾時（沒到點，可能被擋住）";
            } else if (command.endedByTimeout()) {
                arrivedText = "! 尾端逾時（沒停穩，檢查 kP / kF / 容許值）";
            } else {
                arrivedText = "停穩";
            }
            telemetry.addData("到點方式", arrivedText);
        } else {
            telemetry.addData("尾端計時", "%.2f / %.2f s", command.getEndSec(), AutoConstants.kPathEndTimeoutSec);
            telemetry.addData("段計時", "%.1f / %.1f s", command.getSegmentSec(), command.getSegmentTimeoutSec());
        }

        // 6-6 輸出速度（場地座標）
        FieldSpeeds output = command.getLastOutput();
        telemetry.addData("輸出", "vx %.2f, vy %.2f m/s（%.2f m/s），ω %.1f°/s",
                output.vxMps, output.vyMps, output.getSpeedMps(), Math.toDegrees(output.omegaRadPerSec));

        // 6-7 曲線進度
        CurveFollower follower = command.getCurveFollower();
        if (follower != null) {
            telemetry.addData("曲線", "s = %.2f / %.2f m，偏離 %.1f cm（%s）",
                    follower.getProgressMeters(), command.segment.curve.getLengthMeters(),
                    DistanceUnit.METER.toCm(follower.getCrossTrackErrorMeters()),
                    follower.isHandedOff() ? "已交接 DriveToPose" : "跟隨中");
        }
    }

    // =====================================================================
    // 7. 工具方法
    // =====================================================================

    /** 狀態文字 */
    private String getStateText() {
        switch (state) {
            case RUN_SEGMENT:
                return "跑路徑";
            case ACTION_WAIT:
                Runnable action = commands.get(segmentIndex).segment.action;
                return "動作 / 等待（" + (action instanceof SegmentAction ? ((SegmentAction) action).name : "-") + "）";
            case DONE:
            default:
                return "Auto 完成";
        }
    }

    /** Pose2d（m, rad）→ 顯示用文字（in, deg，跟 Pedro Visualizer 同單位） */
    private static String formatPose(Pose2d pose) {
        return String.format("(%.1f, %.1f in, %.1f°)",
                DistanceUnit.METER.toInches(pose.getX()),
                DistanceUnit.METER.toInches(pose.getY()),
                Math.toDegrees(pose.getHeading()));
    }

    /** 更新 loop 時間：本圈、最大值 */
    private void updateLoopTime() {
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        loopMaxMs = Math.max(loopMaxMs, loopMs);
    }

    // =====================================================================
    // 8. 內部類別
    // =====================================================================

    // 8-1 狀態機的狀態
    private enum AutoState {
        RUN_SEGMENT,   // 跑目前這段
        ACTION_WAIT,   // 到點後的動作 / 等待
        DONE           // 全部完成
    }

    // 8-2 一段的動作：動作內容 + 做完後等待的秒數
    private static final class SegmentAction implements Runnable {
        final String name;
        final double waitSec;        // 單位 s
        private final Runnable body;

        SegmentAction(String name, double waitSec, Runnable body) {
            this.name = name;
            this.waitSec = Math.max(0.0, waitSec);
            this.body = body;
        }

        @Override
        public void run() {
            if (body != null) {
                body.run();
            }
        }
    }
}
