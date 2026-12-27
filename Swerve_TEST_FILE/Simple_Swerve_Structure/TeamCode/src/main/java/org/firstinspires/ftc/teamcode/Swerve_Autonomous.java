package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;

import java.util.ArrayList;
import java.util.List;

/**
 * Swerve 自動（Pedro Pathing）
 *
 * 要改路線只改 2. buildSteps()：每一行 addStep() 就是一段，由上往下跑
 *
 * 座標：場地座標，in / rad，逆時針為正；startPose 是車子一開始在場地的哪裡
 *
 * 流程：走路徑 → 到點做動作 → 停留 → 下一段；最後一段正常到點，會自己守住位置（逾時就不會）
 *   - 逾時：每段給 2 s + 路徑長 / 10，走不到就停車、跳下一段（避免被擋住後整場不動）
 *   - 讀不到 Pinpoint 超過 0.2 s：直接結束自動，不再移動
 *
 * Auto → TeleOp：每圈 SwerveSubsystem.savePose(目前位置)，TeleOp 建 SwerveSubsystem 時接手
 * ! 不要在這裡建 SwerveSubsystem（會搶 Pinpoint）
 * ! 按 INIT 時車子要靜止：Pinpoint 正在校正 IMU
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 路線（學生改這裡）
 *   3. OpObject 生命週期（Init / InitLoop / Start / Loop / Stop）
 *   4. 步驟流程
 *   5. Auto → TeleOp 位置交接
 *   6. Telemetry
 *   7. 內部類別：Step
 */
@Autonomous(name = "Swerve_Autonomous", group = "Swerve")
public class Swerve_Autonomous extends OpObject {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    /** 還沒按 START / 走路徑中 / 到點後停留 / 全部跑完 / 讀不到位置而結束 */
    private enum State { WAITING, DRIVING, PAUSING, DONE, LOST }

    // 1-1 硬體
    private Follower follower;
    private PedroConstants.SafePinpoint pinpoint;
    private PedroConstants.CompensatedSwerve drivetrain;       // 電池電壓從這裡拿，不另外讀

    // 1-2 步驟與狀態
    private Pose startPose = Pose.zero();                      // 起點 (in / rad)，buildSteps() 會設定
    private final List<Step> steps = new ArrayList<>();
    private int stepIndex = 0;                                 // 目前第幾段（從 0 開始）
    private State state = State.WAITING;
    private final ElapsedTime stateTimer = new ElapsedTime();  // 進入目前狀態多久
    private int timeoutCount = 0;                              // 有幾段是逾時結束的

    // =====================================================================
    // 2. 路線（學生改這裡）
    // =====================================================================

    /**
     * 所有路徑都寫在這裡
     *   直線：line(起點, 終點)；曲線：curve(起點, 控制點, 終點)
     *   朝向：.constant(角度) 固定不轉；.linear(起點, 終點) 邊走邊轉
     *   限速：最後加 .with(PedroConstants.foresightConfig.maxPathSpeed.at(0.4))，數字越小越慢（0.4 大約是最高速的 6 成，0.7 以上等於沒限）
     *
     * ! 要繞過東西的曲線一定要限速：全速走曲線會往內切約 2 ~ 4 in（模擬值），可能撞到要繞開的東西
     * ! 不能只原地轉（起點和終點同一點，INIT 會出錯）：要邊走邊轉，而且至少走 6 in
     * ! 走不到 6 in 又要轉很多時，到點那一刻車頭還沒轉完，動作不要放在這一段
     */
    private void buildSteps() {
        // TODO: 換成實際場地位置
        Pose score = new Pose(24, 0, 0);                         // 往前 24 in
        Pose pickup = new Pose(24, 24, Math.toRadians(90));      // 往左 24 in 並轉 90°
        Pose curveControl = new Pose(0, 24);                     // 回程曲線的控制點
        startPose = new Pose(0, 0, 0);

        // TODO: () -> { } 裡放得分 / 拿取動作，並把停留時間改成動作需要的時間
        addStep("去得分點", line(startPose, score).constant(0), 1.0, () -> { });
        addStep("去拿取點", line(score, pickup).linear(score, pickup), 1.0, () -> { });
        addStep("曲線回起點", curve(pickup, curveControl, startPose).linear(pickup, startPose), 0.0, () -> { });
    }

    /**
     * 加一段
     *
     * @param name     畫面顯示的名稱
     * @param path     路徑
     * @param pauseSec 到點後停留多久 (s)
     * @param onArrive 這段結束時做一次的動作
     *                 ! 被擋住、逾時也會做。放置、夾取這種到點才能做的，後面加 .onlyWhenArrived()
     */
    private Step addStep(String name, Path path, double pauseSec, Runnable onArrive) {
        Step step = new Step(name, path, pauseSec, onArrive);
        steps.add(step);
        return step;
    }

    // =====================================================================
    // 3. OpObject 生命週期
    // =====================================================================

    @Override
    public void Init() {
        buildSteps();
        follower = PedroConstants.create(hardwareMap);
        pinpoint = (PedroConstants.SafePinpoint) follower.localizer;
        drivetrain = (PedroConstants.CompensatedSwerve) follower.drivetrain;
        follower.setPose(startPose);
    }

    @Override
    public void InitLoop() {
        follower.update();   // 還沒有路徑，只更新位置，車子不會動
        telemetry.clear();
        String unsavedPods = drivetrain.getUnsavedPods();
        telemetry.addLine(pinpoint.isLost() ? "! 讀不到 Pinpoint：檢查 I2C 線與里程輪線，接好後重新按 INIT"
                : !unsavedPods.isEmpty() ? "! 先不要按 START：" + unsavedPods + " 還沒存零點，用調參網頁「輪子零點」存"
                : "可以開始");
        telemetry.addData("Pinpoint", pinpoint.statusText());
        telemetry.addData("路線", "共 %d 段", steps.size());
        addPoseTelemetry();
    }

    @Override
    public void Start() {
        follower.setPose(startPose);
        startStep(0);
    }

    @Override
    public void Loop() {
        follower.update();
        updateSteps();
        if (state != State.LOST) savePoseForTeleOp();
        if (Debug.isLogCycle()) addTelemetry();
    }

    @Override
    public void Stop() {
        if (follower == null) return;
        stopDriving();
        if (state == State.WAITING || state == State.LOST) return;   // 沒開始過或位置不能相信，不存
        // * 斷電後車子還會滑、轉一小段，等它停下再存位置，TeleOp 的朝向才對
        // ! 最多等 0.5 s：SDK 等超過 0.9 s 會強制重開 App。圈數上限不可拿掉：測試用的時鐘不會走，只看時間會卡死
        ElapsedTime sliding = new ElapsedTime();
        for (int i = 0; i < 500 && sliding.seconds() < 0.5; i++) {
            follower.update();
            if (!pinpoint.isLost()) savePoseForTeleOp();
        }
    }

    // =====================================================================
    // 4. 步驟流程
    // =====================================================================

    /** 每圈檢查一次：要不要換到下一個狀態 */
    private void updateSteps() {
        // 4-1 位置不能相信就停車
        // ! 不會自己恢復：Pinpoint 斷電重開後位置會從 (0, 0, 0) 重新算，繼續走會走錯地方
        if (state != State.LOST && pinpoint.isLost()) {
            stopDriving();
            setState(State.LOST);
        }

        // 4-2 走路徑中：到點或逾時 → 做動作、開始停留
        if (state == State.DRIVING) {
            Step step = steps.get(stepIndex);
            boolean arrived = !follower.isBusy();
            if (arrived || stateTimer.seconds() > step.timeoutSec) {
                if (!arrived) {
                    timeoutCount++;
                    stopDriving();   // 被擋住時不要一直推；正常到點則保持守住位置
                }
                if (arrived || !step.onlyWhenArrived) step.onArrive.run();
                setState(State.PAUSING);
            }
        }

        // 4-3 停留時間到 → 下一段
        if (state == State.PAUSING && stateTimer.seconds() >= steps.get(stepIndex).pauseSec) {
            startStep(stepIndex + 1);
        }
    }

    /** 開始第 index 段；沒有下一段就結束（正常到點的話，Follower 會繼續守住最後的位置） */
    private void startStep(int index) {
        if (index >= steps.size()) {
            setState(State.DONE);
            return;
        }
        stepIndex = index;
        follower.follow(steps.get(index).path);
        setState(State.DRIVING);
    }

    private void setState(State newState) {
        state = newState;
        stateTimer.reset();
    }

    /** 立刻停車 */
    private void stopDriving() {
        // ! follower.stop() 只是放掉路徑，馬達要等下一次 update() 才會停，所以要再叫底盤停一次
        follower.stop();
        follower.drivetrain.stop();
    }

    // =====================================================================
    // 5. Auto → TeleOp 位置交接
    // =====================================================================

    /**
     * 每圈存位置給 TeleOp
     * ! Pedro 是 in / rad，savePose() 要 m / rad，x、y 要先換成公尺
     */
    private void savePoseForTeleOp() {
        Pose pose = follower.pose();
        SwerveSubsystem.savePose(new Pose2d(
                DistanceUnit.INCH.toMeters(pose.x()),
                DistanceUnit.INCH.toMeters(pose.y()),
                pose.heading()));
    }

    // =====================================================================
    // 6. Telemetry
    // =====================================================================

    /** 自動中的畫面（約 0.1 s 更新一次；迴圈時間由 OpObject 顯示） */
    private void addTelemetry() {
        telemetry.addData("狀態", stateText());
        if (state == State.DRIVING) {
            telemetry.addData("還差", "%.1f in｜%.1f / %.1f s", follower.pose().distance(
                    steps.get(stepIndex).path.endPose()), stateTimer.seconds(), steps.get(stepIndex).timeoutSec);
        }
        addPoseTelemetry();
        telemetry.addData("逾時段數", timeoutCount);
    }

    /** 位置與電池 */
    private void addPoseTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("位置", "x %.1f in, y %.1f in, %.1f°",
                pose.x(), pose.y(), Math.toDegrees(Angle.normalizeSigned(pose.heading())));
        double volts = drivetrain.getBatteryVolts();
        telemetry.addData("電池", "%.1f V%s", volts, volts < DriveConstants.kLowBatteryVolts ? "（! 偏低，請更換）" : "");
    }

    /** 例如「第 2 / 3 段：去拿取點｜行駛中」 */
    private String stateText() {
        if (state == State.LOST) return "! 讀不到 Pinpoint，已停車：檢查 I2C 線與里程輪線";
        if (state == State.DONE) return "全部跑完";
        return String.format("第 %d / %d 段：%s｜%s", stepIndex + 1, steps.size(),
                steps.get(stepIndex).name, state == State.DRIVING ? "行駛中" : "停留中");
    }

    // =====================================================================
    // 7. 內部類別
    // =====================================================================

    /** 一段路徑 + 到點後要做的事 */
    private static final class Step {
        final String name;
        final Path path;
        final double pauseSec;      // 單位 s
        final Runnable onArrive;
        final double timeoutSec;    // 單位 s：走超過這麼久就放棄
        boolean onlyWhenArrived;    // true = 逾時就不做動作

        Step(String name, Path path, double pauseSec, Runnable onArrive) {
            this.name = name;
            this.path = path;
            this.pauseSec = pauseSec;
            this.onArrive = onArrive;
            // 鎖死，不調：基本 2 s，再加上用很慢的 10 in/s 走完全程的時間
            this.timeoutSec = 2.0 + path.curve.length() / 10.0;
        }

        /** 真的到點才做動作；被擋住就跳過 */
        Step onlyWhenArrived() {
            onlyWhenArrived = true;
            return this;
        }
    }
}
