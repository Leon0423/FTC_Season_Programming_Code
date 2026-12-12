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
import org.firstinspires.ftc.teamcode.Swerve.auto.AutoMath;
import org.firstinspires.ftc.teamcode.Swerve.auto.FieldSpeeds;
import org.firstinspires.ftc.teamcode.Swerve.auto.FollowCurveCommand;
import org.firstinspires.ftc.teamcode.Swerve.auto.PathBuilder;
import org.firstinspires.ftc.teamcode.Swerve.auto.PathSegment;
import org.firstinspires.ftc.teamcode.Swerve.auto.PinpointWatchdog;
import org.firstinspires.ftc.teamcode.Swerve.auto.SegmentRunner;

import java.util.ArrayList;
import java.util.List;

/**
 * 自寫 Swerve 自動（不用 Pedro Pathing，計畫 1-5、2-4）
 *
 *   用法 B：LinearOpMode 狀態機，每段自己呼叫 Command 的 initialize() / execute() / isFinished() / end()
 *   每段 = 「速度上限 + 終點位置 + 終點車頭角度」；直線 = DriveToPoseCommand，曲線 = FollowCurveCommand
 *   每段到點（停滿 settleTimeSec，或尾端逾時 pathEndTimeoutSec，或段逾時）→ stopModules() → 做動作 → 等待（可選）→ 下一段
 *   - 段逾時 = 被擋住保護：超過這段的預估時間還沒到點就強制換段（見 AutoConstants.kSegmentTimeoutScale）
 *
 *   座標：Pedro 場地座標（英寸 / deg，逆時針為正，heading 0 = 朝 +x），可直接從 Pedro Visualizer 抄點
 *   - 英寸 / deg → m / rad 只在 PathBuilder 換算一次
 *   - 路徑寫在 4 區 buildPath()，起點寫在 1-1
 *
 *   流程：
 *     init   建 SwerveSubsystem、所有路徑段（曲線取樣、速度表都在這裡算好）；
 *            init 迴圈持續 periodic()，Pinpoint 不是 READY 時顯示「Pinpoint 尚未就緒」
 *     start  resetOdometry(起點) → 下一圈檢查位置離起點 < 1 cm、朝向 < 1°，不符就再重設（有時間上限）
 *     每圈   periodic() → Pinpoint 檢查 → 狀態機 → PoseStorage.save() → telemetry
 *     Pinpoint 檢查（規則 C）：OpMode 層級一個 watchdog，START_CHECK 之後每圈都檢查（跑路徑、動作等待、完成後都算），
 *            整場 Auto 不 reset，跨段的連續異常圈數不會被清掉
 *     Pinpoint 連續 N 圈不是 READY → 顯示「Pinpoint 掉線：狀態 = XXX，Auto 已停止」→ 停車，Auto 結束
 *            （停在迴圈裡繼續顯示 telemetry，直到按 STOP）
 *
 *   Auto → TeleOp：Pinpoint 正常時每圈 PoseStorage.save(目前位置)，TeleOp 建 SwerveSubsystem 時接手
 *     - Auto 中止（ABORTED）或本場 Pinpoint 曾判定掉線後就不再存，保留最後一筆正常的值
 *
 * 檔案分區：
 *   1. 欄位：起點、速度、起點確認設定（給人改的常數）
 *   2. 欄位：底盤 / 路徑 / 狀態機 / loop 計時
 *   3. 主流程 runOpMode
 *   4. 路徑設定（buildPath：在這裡寫路徑）
 *   5. 狀態機
 *   6. 段的動作
 *   7. Telemetry
 *   8. 工具方法
 *   9. 內部類別（AutoState、SegmentAction）
 *
 *   每段的 Command 包裝用共用的 Swerve/auto/SegmentRunner（AutoLiveTuner 也用同一個）
 */
// ! 不要同時跑 Pedro 的 Swerve_Autonomous（兩邊都會搶 Pinpoint）；這個 OpMode 只建 SwerveSubsystem
// ! Auto 位置準度完全依賴 Pinpoint（驅動馬達沒裝 encoder），Pinpoint 方向 / offset 要先用 _3_PinpointTest 確認
@Autonomous(name = "Swerve_PoseAuto", group = "Swerve")
public class Swerve_PoseAuto extends LinearOpMode {

    // =====================================================================
    // 1. 欄位：起點、速度、起點確認設定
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

    // 1-3 start 後的起點確認：位置 / 朝向都在容許範圍內才開始跑第一段
    private static final double kStartCheckPositionToleranceMeters = 0.01; // 單位 m（= 1 cm）
    private static final double kStartCheckHeadingToleranceDeg = 1.0;      // 單位 deg
    private static final double kStartCheckHeadingToleranceRad =
            Math.toRadians(kStartCheckHeadingToleranceDeg);                // deg → rad 只在這裡換算一次
    // * Pinpoint 寫入位置可能慢一圈才讀得回來、START 當下也可能剛好一圈 I2C 異常，
    // * 所以用「時間」限制而不是次數：這段時間內一直重試，過了還不通過才中止
    private static final double kStartCheckTimeoutSec = 0.5;               // 單位 s

    // =====================================================================
    // 2. 欄位：底盤 / 路徑 / 狀態機 / loop 計時
    // =====================================================================

    // 2-1 底盤、調參值、路徑
    private SwerveSubsystem swerve;
    private AutoGains gains;
    private Pose2d startPose;                                  // 起點（m, rad）
    private final List<SegmentRunner> runners = new ArrayList<>();

    // 2-2 狀態機
    private AutoState state = AutoState.START_CHECK;
    private int segmentIndex = 0;                              // 目前第幾段（從 0 開始）
    private int startResetCount = 0;                           // start 後已經重設起點幾次（telemetry 用）
    private final ElapsedTime startCheckTimer = new ElapsedTime(); // 起點確認計時
    private double startCheckErrorMeters = 0.0;                // 起點確認：位置誤差，單位 m
    private double startCheckErrorRad = 0.0;                   // 起點確認：朝向誤差，單位 rad
    private String abortReason = "";                           // Auto 中止原因（telemetry 顯示）
    private final ElapsedTime actionTimer = new ElapsedTime(); // 動作做完後的等待計時
    private double actionWaitSec = 0.0;                        // 這段動作做完後要等多久，單位 s
    // * 規則 C：整場 Auto 共用一個 Pinpoint 檢查，不 reset（各段 Command 自己的 watchdog 每段會 reset）
    private final PinpointWatchdog autoWatchdog = new PinpointWatchdog(AutoConstants.kPinpointFaultSamples);

    // 2-3 loop 計時
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0.0;                               // 單位 ms：這一圈花的時間
    private double loopMaxMs = 0.0;                            // 單位 ms：start 後最慢的一圈

    // =====================================================================
    // 3. 主流程
    // =====================================================================

    @Override
    public void runOpMode() throws InterruptedException {
        // 3-1 建底盤（建構子會讀電壓、設陀螺儀；PoseStorage 的舊值會在這裡被用掉）
        swerve = new SwerveSubsystem(hardwareMap);

        try {
            // 3-2 調參值與所有路徑段（曲線取樣表、速度表都在 init 算好）
            gains = AutoGains.defaults();
            PathBuilder builder = buildPath(gains);
            startPose = builder.getStartPose();
            for (PathSegment segment : builder.build()) {
                runners.add(new SegmentRunner(segment, swerve, gains));
            }

            // 3-3 init 時先設一次起點（init 畫面就能看到起點位置）
            swerve.resetOdometry(startPose);

            // 3-4 init 迴圈：持續更新 Pinpoint，顯示是否就緒
            while (opModeInInit()) {
                swerve.periodic();
                updateInitTelemetry();
            }
            waitForStart();
            if (isStopRequested()) {
                return;  // finally 會停車
            }

            // 3-5 start：再重設一次起點，下一圈 START_CHECK 確認
            swerve.resetOdometry(startPose);
            startResetCount = 1;
            startCheckTimer.reset();
            state = AutoState.START_CHECK;
            loopTimer.reset();

            // 3-6 主迴圈（Auto 完成 / 中止後也留在這裡顯示 telemetry，直到按 STOP）
            while (opModeIsActive()) {
                updateLoopTime();
                swerve.periodic();          // ! 用法 B：每圈自己呼叫，而且只呼叫一次
                checkPinpoint();
                updateStateMachine();
                savePoseForTeleOp();
                updateTelemetry();
            }
        } finally {
            // 3-7 所有離開路徑（STOP、時間到、例外）都要停車
            if (segmentIndex < runners.size()) {
                runners.get(segmentIndex).end(true);
            }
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

    /**
     * 規則 C：START_CHECK 之後每圈檢查 Pinpoint，連續 N 圈不是 READY 就中止
     *   - RUN_SEGMENT / ACTION_WAIT：判定掉線 → 結束這段 Command、中止 Auto
     *   - DONE / ABORTED：只更新（記住掉線），savePoseForTeleOp() 之後就不再存位置
     * ! 掉線後 Pinpoint 可能重新上電回到 READY，但位置會變成 (0, 0, 0°)，所以判定後整場都鎖住
     */
    private void checkPinpoint() {
        if (state == AutoState.START_CHECK) {
            return;  // 起點確認自己檢查 isPinpointReady()
        }
        // 5-0 已判定掉線就不再重複中止
        boolean wasFaulted = autoWatchdog.isFaulted();
        boolean faulted = autoWatchdog.update(swerve.isPinpointReady());
        if (!faulted || wasFaulted) {
            return;
        }
        if (state == AutoState.RUN_SEGMENT || state == AutoState.ACTION_WAIT) {
            runners.get(segmentIndex).end(true);
            abortAuto("Pinpoint 掉線：狀態 = " + swerve.getPinpointStatus() + "，Auto 已停止");
        }
    }

    private void updateStateMachine() {
        switch (state) {
            case START_CHECK:
                updateStartCheck();
                break;
            case RUN_SEGMENT:
                updateSegment();
                break;
            case ACTION_WAIT:
                updateActionWait();
                break;
            case DONE:
            case ABORTED:
            default:
                // * 完成 / 中止後每圈都停車，留在迴圈裡顯示 telemetry
                swerve.stopModules();
                break;
        }
    }

    /** START_CHECK：位置離起點 < 1 cm、朝向 < 1°，而且 Pinpoint 正常，才開始第一段 */
    private void updateStartCheck() {
        swerve.stopModules();

        // 5-1 量起點誤差
        Pose2d pose = swerve.getPose();
        startCheckErrorMeters = Math.hypot(pose.getX() - startPose.getX(), pose.getY() - startPose.getY());
        startCheckErrorRad = AutoMath.angleWrapRad(pose.getHeading() - startPose.getHeading());

        // 5-2 通過 → 第一段
        if (swerve.isPinpointReady()
                && startCheckErrorMeters < kStartCheckPositionToleranceMeters
                && Math.abs(startCheckErrorRad) < kStartCheckHeadingToleranceRad) {
            segmentIndex = 0;
            state = runners.isEmpty() ? AutoState.DONE : AutoState.RUN_SEGMENT;
            return;
        }

        // 5-3 時間用完 → 中止（位置不可信，不能開始跑）
        if (startCheckTimer.seconds() >= kStartCheckTimeoutSec) {
            abortAuto(String.format("起點確認失敗：%.1f s 內（重設 %d 次）誤差 %.1f cm / %.1f°，Pinpoint = %s，Auto 已停止",
                    kStartCheckTimeoutSec, startResetCount, DistanceUnit.METER.toCm(startCheckErrorMeters),
                    Math.toDegrees(startCheckErrorRad), swerve.getPinpointStatus()));
            return;
        }

        // 5-4 Pinpoint 正常但位置不符 → 再重設一次（寫入可能慢一圈）
        // * Pinpoint 不是 READY 時重設也寫不進去，只等它恢復
        if (swerve.isPinpointReady()) {
            swerve.resetOdometry(startPose);
            startResetCount++;
        }
    }

    /** RUN_SEGMENT：跑目前這段的 Command（用法 B） */
    private void updateSegment() {
        SegmentRunner runner = runners.get(segmentIndex);

        // 5-5 這段第一圈：initialize（設目標、reset Pinpoint 檢查、dt 計時）
        if (!runner.isStarted()) {
            runner.initialize();
        }

        // 5-6 Pinpoint 檢查 → 算速度 → drive()
        runner.execute();
        if (!runner.isFinished()) {
            return;
        }

        // 5-7 這段結束：Pinpoint 掉線 → 中止整個 Auto，後面的段都不跑
        boolean aborted = runner.wasAborted();
        runner.end(aborted);
        if (aborted) {
            abortAuto(runner.getAbortReason());
            return;
        }

        // 5-8 到點：先停車，再做動作
        swerve.stopModules();
        runSegmentAction(runner.segment);
    }

    /** ACTION_WAIT：動作做完後等待指定秒數，再換下一段 */
    private void updateActionWait() {
        swerve.stopModules();
        if (actionTimer.seconds() < actionWaitSec) {
            return;
        }
        segmentIndex++;
        state = segmentIndex >= runners.size() ? AutoState.DONE : AutoState.RUN_SEGMENT;
    }

    /** 中止整個 Auto：停車、記下原因，之後只顯示 telemetry */
    private void abortAuto(String reason) {
        abortReason = reason;
        state = AutoState.ABORTED;
        swerve.stopModules();
    }

    // =====================================================================
    // 6. 段的動作
    // =====================================================================

    /**
     * 執行這段到點後的動作（已經 stopModules()），然後進入 ACTION_WAIT
     * ! 動作執行時不會呼叫 periodic()，不要在動作裡阻塞太久；要等待請用 action() 的 waitSec
     */
    // * 段逾時（沒到點，可能被擋住）時一樣執行這段的動作，再換下一段（使用者決定）
    private void runSegmentAction(PathSegment segment) {
        // 6-1 執行動作（可為 null）
        Runnable segmentAction = segment.action;
        actionWaitSec = 0.0;
        if (segmentAction != null) {
            segmentAction.run();
            if (segmentAction instanceof SegmentAction) {
                actionWaitSec = ((SegmentAction) segmentAction).waitSec;
            }
        }

        // 6-2 開始等待計時
        actionTimer.reset();
        state = AutoState.ACTION_WAIT;
    }

    // =====================================================================
    // 7. Telemetry
    // =====================================================================

    /** init 迴圈的畫面 */
    private void updateInitTelemetry() {
        telemetry.addLine("! 不要同時跑 Pedro 的 Swerve_Autonomous（會搶 Pinpoint）");
        telemetry.addData("Pinpoint", swerve.isPinpointReady()
                ? "READY"
                : "Pinpoint 尚未就緒（狀態 = " + swerve.getPinpointStatus() + "）");
        telemetry.addData("起點", formatPose(startPose));
        telemetry.addData("目前", formatPose(swerve.getPose()));
        telemetry.addData("路徑", "%d 段", runners.size());
        for (SegmentRunner runner : runners) {
            telemetry.addLine("  " + runner.segment.label);
        }
        swerve.addTelemetry(telemetry);
        telemetry.update();
    }

    /** 主迴圈的畫面 */
    private void updateTelemetry() {
        // 7-1 狀態
        telemetry.addData("狀態", getStateText());
        if (state == AutoState.ABORTED) {
            telemetry.addLine(abortReason);
        }

        // 7-2 目前這段
        if (state == AutoState.RUN_SEGMENT || state == AutoState.ACTION_WAIT) {
            addSegmentTelemetry(runners.get(segmentIndex));
        } else if (state == AutoState.START_CHECK) {
            telemetry.addData("起點確認", "誤差 %.1f cm / %.1f°（重設 %d 次，%.2f / %.2f s）",
                    DistanceUnit.METER.toCm(startCheckErrorMeters), Math.toDegrees(startCheckErrorRad),
                    startResetCount, startCheckTimer.seconds(), kStartCheckTimeoutSec);
        }

        // 7-3 位置、Pinpoint（含整場 Auto 的連續異常圈數）、loop 時間
        telemetry.addData("目前", formatPose(swerve.getPose()));
        telemetry.addData("Pinpoint", swerve.getPinpointStatus());
        telemetry.addData("Pinpoint 檢查", "連續異常 %d / %d 圈%s",
                autoWatchdog.getBadCount(), AutoConstants.kPinpointFaultSamples,
                autoWatchdog.isFaulted() ? "（已判定掉線，不再存位置給 TeleOp）" : "");
        telemetry.addData("Loop", "%.1f ms（%.0f Hz）  最慢 %.1f ms",
                loopMs, loopMs > 0 ? 1000.0 / loopMs : 0.0, loopMaxMs);
        swerve.addTelemetry(telemetry);
        telemetry.update();
    }

    /** 目前這段的目標、誤差、輸出、曲線進度 */
    private void addSegmentTelemetry(SegmentRunner runner) {
        // 7-4 第幾段、目標
        telemetry.addData("段", "%d / %d：%s", segmentIndex + 1, runners.size(), runner.segment.label);
        telemetry.addData("目標", formatPose(runner.segment.targetPose));

        // 7-5 誤差（cm / deg 顯示）
        telemetry.addData("誤差", "距離 %.1f cm，朝向 %.1f°",
                DistanceUnit.METER.toCm(runner.getDistanceErrorMeters()),
                Math.toDegrees(runner.getHeadingErrorRad()));

        // 7-5-1 尾端逾時：計時中顯示秒數；到點後顯示是「停穩」還是「逾時」
        if (state == AutoState.ACTION_WAIT) {
            String arrivedText;
            if (runner.endedBySegmentTimeout()) {
                arrivedText = "! 段逾時（沒到點，可能被擋住）";
            } else if (runner.endedByTimeout()) {
                arrivedText = "! 尾端逾時（沒停穩，檢查 kP / kF / 容許值）";
            } else {
                arrivedText = "停穩";
            }
            telemetry.addData("到點方式", arrivedText);
        } else {
            telemetry.addData("尾端計時", "%.2f / %.2f s", runner.getEndSec(), gains.pathEndTimeoutSec);
            telemetry.addData("段計時", "%.1f / %.1f s", runner.getSegmentSec(), runner.getSegmentTimeoutSec());
        }

        // 7-6 輸出速度（場地座標）
        FieldSpeeds output = runner.getLastOutput();
        telemetry.addData("輸出", "vx %.2f, vy %.2f m/s（%.2f m/s），ω %.1f°/s",
                output.vxMps, output.vyMps, output.getSpeedMps(), Math.toDegrees(output.omegaRadPerSec));

        // 7-7 曲線進度
        if (runner.curveCommand != null) {
            FollowCurveCommand curveCommand = runner.curveCommand;
            telemetry.addData("曲線", "s = %.2f / %.2f m，偏離 %.1f cm（%s）",
                    curveCommand.getProgressMeters(), curveCommand.getLengthMeters(),
                    DistanceUnit.METER.toCm(curveCommand.getCrossTrackErrorMeters()),
                    curveCommand.isHandedOff() ? "已交接 DriveToPose" : "跟隨中");
        }
    }

    // =====================================================================
    // 8. 工具方法
    // =====================================================================

    /**
     * Pinpoint 正常時才存位置給 TeleOp
     * ! Auto 中止（ABORTED）或本場 Pinpoint 曾判定掉線後就不再存：
     * ! 掉線後的位置不可信（重新上電會變 (0, 0, 0°)），保留最後一筆正常的值
     */
    private void savePoseForTeleOp() {
        if (state != AutoState.START_CHECK
                && state != AutoState.ABORTED
                && !autoWatchdog.isFaulted()
                && swerve.isPinpointReady()) {
            PoseStorage.save(swerve.getPose());
        }
    }

    /** 狀態文字 */
    private String getStateText() {
        switch (state) {
            case START_CHECK:
                return "確認起點";
            case RUN_SEGMENT:
                return "跑路徑";
            case ACTION_WAIT:
                return "動作 / 等待（" + getActionName(runners.get(segmentIndex).segment) + "）";
            case DONE:
                return "Auto 完成";
            case ABORTED:
                return "Auto 已停止";
            default:
                return state.name();
        }
    }

    /** 動作名稱（沒有名稱時顯示 "-"） */
    private static String getActionName(PathSegment segment) {
        return segment.action instanceof SegmentAction ? ((SegmentAction) segment.action).name : "-";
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
    // 9. 內部類別
    // =====================================================================

    // 9-1 狀態機的狀態
    private enum AutoState {
        START_CHECK,   // start 後確認起點
        RUN_SEGMENT,   // 跑目前這段
        ACTION_WAIT,   // 到點後的動作 / 等待
        DONE,          // 全部完成
        ABORTED        // Pinpoint 掉線或起點確認失敗
    }

    // 9-2 一段的動作：動作內容 + 做完後等待的秒數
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
