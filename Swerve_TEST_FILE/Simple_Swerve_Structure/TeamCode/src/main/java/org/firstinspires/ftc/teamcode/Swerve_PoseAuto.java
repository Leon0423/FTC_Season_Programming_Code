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
 * 自寫 Swerve 自動（不用 Pedro Pathing）
 *
 * 要改路徑：只改 1-1 起點和第 3 區 buildPath()，其他不用動
 * 不想手寫：開 DesktopSim → 左邊清單的「自動路徑」，用滑鼠拖好，按「複製 Java」，貼過來取代整個 buildPath()（起點也在裡面，1-1 就用不到）
 *
 * 每一段：開到終點 → 停穩 → 做動作 → 等待（可選）→ 下一段；寫了 passThrough() 的段不停車
 * 被擋住：超過這段的時間上限就放棄這段，繼續下一段
 * 讀不到 Pinpoint 或里程輪：立刻停車，整場不再動（不知道自己在哪裡，亂開會撞）
 *
 * 座標：Pedro 場地座標（in / deg，逆時針為正，0° = 朝 +x），可直接從 Pedro Visualizer 抄點
 *
 * ! INIT 時車子要靜止不動（約 1 s）：正在校正 Pinpoint 的 IMU
 * ! 位置全靠 Pinpoint（驅動馬達沒有編碼器），先用「Test_3_Pinpoint」確認方向
 *
 * 檔案分區：
 *   1. 欄位
 *   2. OpObject 生命週期（Init / InitLoop / Start / Loop / Stop）
 *   3. 路徑設定（在這裡寫路徑）
 *   4. 狀態機
 *   5. Telemetry
 *   6. 內部類別 AutoState
 */
@Autonomous(name = "Swerve_PoseAuto", group = "Swerve")
public class Swerve_PoseAuto extends OpObject {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 起點（Pedro 場地座標，從 Pedro Visualizer 抄）
    // TODO: 換成實際場地起點
    private static final double kStartXInches = 0.0;        // 單位 in
    private static final double kStartYInches = 0.0;        // 單位 in
    private static final double kStartHeadingDeg = 0.0;     // 單位 deg，範圍 -180 ~ 180，逆時針為正

    // 1-2 每段速度上限（各段也可以自己填；24 in 的短段最高只跑到 ≈ 1.1 m/s）
    private static final double kSegmentSpeedMps = 1.2;     // 單位 m/s

    // 1-3 底盤、路徑
    private SwerveSubsystem swerve;
    private Pose2d startPose;                                  // 單位 m / rad
    private final List<SegmentCommand> commands = new ArrayList<>();
    private double[] pathXY;                                   // 畫在 Panels 場地上的點，單位 m

    // 1-4 狀態機
    private AutoState state = AutoState.RUN;
    private boolean started;                                   // 按過 START 了嗎
    private int segmentIndex = 0;                              // 目前第幾段（從 0 開始）
    private long waitEndNanos;                                 // 單位 ns：等到這個時間才走下一段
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

        // 2-2 路徑（取樣和速度表都在 INIT 算好，開始後只查表）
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
        if (!started) return;   // 只按了 INIT 就 STOP：不能蓋掉上一次自動真正結束的位置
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

    // 範例：曲線 + 邊走邊轉 + 不停車。整段複製、改數字就能用（取代 buildPath() 的 return）
    //
    // return new PathBuilder(8.0, 64.0, 0.0, gains)
    //         // 直線衝出去，不停車；經過 (32, 64) 時升起手臂（車子還在跑，等待秒數一定要是 0）
    //         .line(32.0, 64.0).speed(1.4)
    //         .passThrough()
    //         .then(action("升手臂", 0.0, () -> { /* 手臂程式 */ }))
    //         // 貝茲曲線到 (56, 96)，走到終點時車頭剛好轉到 90°
    //         .curve(new double[][]{{56.0, 64.0}}, 56.0, 96.0).heading(90.0).speed(1.2)
    //         .then(action("放置", 0.5, () -> { /* 夾爪打開 */ }).onlyWhenArrived())
    //         // 倒車回來：車尾朝前進方向，車頭維持 90°
    //         .line(56.0, 64.0)
    //         .then(action("收手臂", 0.0, () -> { /* 手臂程式 */ }));
    //
    // 從 Pedro Visualizer 抄曲線：
    //   new BezierCurve(new Pose(32, 64), new Pose(56, 64), new Pose(56, 96))
    //   第一個 Pose 不抄（自動接上一段終點）、中間的抄進 {{ }}（可以很多個）、最後一個抄成終點
    //   Linear heading → .heading(終點角度)、Tangential → .tangent()、Constant → 不用寫

    /**
     * 測試路徑（確認座標方向用，跑起來要跟 Visualizer 畫面一致）：
     *   起點 (0, 0, 0°) → 往 +x 24 in → 往 +y 24 in → 原地轉到 90°
     *
     * 一段 = 形狀 + 想要的設定，每段的起點就是上一段的終點；全部寫法列在 PathBuilder 最上面
     */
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

    /**
     * 建立動作
     *
     * @param name    名稱（顯示用）
     * @param waitSec 做完後等幾秒才走下一段；0 = 不等
     * @param body    要做的事。! 不可以在裡面 sleep：車子會停止更新位置
     */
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

    /** 跑目前這段；結束後記錄結果、做動作 */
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

    /** 等待動作完成；同時先把輪子轉到下一段的方向，時間到就能直接出發 */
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

    /** INIT 畫面（OpObject 關掉了 autoClear，所以這裡要自己先 clear） */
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

    /** 主畫面，每秒 10 次；路徑、目標速度的曲線在 Panels 網頁看 */
    private void updateTelemetry() {
        double targetMps = 0.0;
        if (state == AutoState.RUN) {
            addSegmentLine("行駛中");
            SegmentCommand command = commands.get(segmentIndex);
            if (command.isStarted()) {   // 剛換段的那一圈還沒開始，沒有數字可以顯示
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
