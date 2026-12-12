package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.PoseStorage;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.auto.PinpointWatchdog;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Swerve 自動（Pedro Pathing）
 *
 *   座標：英寸 / rad，x 往前、y 往左、逆時針為正（以 setPose 的起點為準）
 *   流程：狀態機，每段路徑跑完（!isBusy）才進下一段；
 *         「到點」與「到點後等待」分成兩個狀態，計時器在到點那一刻才歸零
 *   到點判定（Pedro Foresight）：走到路徑尾端後切到 hold，誤差 / 速度夠小或 hold 超過 100 ms 就 !isBusy
 *   路徑逾時：被擋住、走不到尾端時 isBusy 會一直是 true，超過 kPathTimeoutSec 就當作到點，往下一步
 *   Pinpoint 掉線（規則跟 Swerve_PoseAuto 相同）：連續 kPinpointFaultSamples 圈不是 READY
 *         → 停車、Auto 結束（ABORTED），不再存位置給 TeleOp
 *   Auto → TeleOp：Pinpoint 正常時每圈 PoseStorage.save(目前位置)，TeleOp 建 SwerveSubsystem 時接手
 *   ⚠ 不要在這裡建 SwerveSubsystem（會搶 Pinpoint）
 *
 * 檔案分區：
 *   1. 欄位：Follower / 狀態
 *   2. 欄位：位置點
 *   3. 主流程 runOpMode
 *   4. 路徑建立
 *   5. 狀態機
 *   6. Pinpoint 檢查與 Auto → TeleOp 位置交接
 *   7. Telemetry
 */
@Autonomous(name = "Swerve_Autonomous", group = "Swerve")
public class Swerve_Autonomous extends LinearOpMode {

    // =====================================================================
    // 1. 欄位：Follower / 狀態
    // =====================================================================

    private Follower follower;
    private int pathState = 0;                          // 狀態機目前步驟
    private final ElapsedTime stateTimer = new ElapsedTime(); // 進入目前步驟後經過的時間

    // 1-1 狀態代號（0 以上是正常步驟）
    private static final int kStateDone = -1;           // 全部跑完
    private static final int kStateAborted = -2;        // Pinpoint 掉線，已停車

    // 1-2 時間設定
    private static final double kArrivePauseSec = 1.0;  // 單位 s：到點後等待  TODO: 換成實際得分 / 拿取動作後可刪
    // ! 要比最長那段路徑正常跑完的時間長，否則會在半路就被當成到點
    private static final double kPathTimeoutSec = 5.0;  // 單位 s：單段路徑最長時間  TODO: 依實際路徑長度調整
    private int pathTimeoutCount = 0;                   // 本場因逾時才「到點」的段數（telemetry 用）

    // 1-3 Pinpoint 狀態（只讀狀態，位置仍由 Pedro 的 PinpointLocalizer 更新）
    // * hardwareMap 回傳的是同一個裝置物件，getDeviceStatus() 讀的是 Pedro 這圈 update() 存下的值，不會多讀 I2C
    private GoBildaPinpointDriver pinpoint;
    private final PinpointWatchdog pinpointWatchdog = new PinpointWatchdog(AutoConstants.kPinpointFaultSamples);

    // =====================================================================
    // 2. 欄位：位置點（TODO: 換成實際場地位置）
    // =====================================================================

    private final Pose startPose = new Pose(0, 0, 0);                      // 起點
    private final Pose scorePose = new Pose(24, 0, 0);                     // 往前 24 in
    private final Pose pickupPose = new Pose(24, 24, Math.toRadians(90));  // 往左 24 in 並轉 90°
    private final Pose curveControl = new Pose(0, 24);                     // 回程曲線控制點

    private Path scorePath;   // 起點 → 得分點
    private Path pickupPath;  // 得分點 → 拿取點
    private Path returnPath;  // 拿取點 → 起點（曲線）

    // =====================================================================
    // 3. 主流程
    // =====================================================================

    @Override
    public void runOpMode() throws InterruptedException {
        // 3-1 初始化
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, GyroConstants.kPinpointName);
        buildPaths();

        // 3-2 等待開始（init 期間持續更新定位，方便看 telemetry；Follower 是 IDLE，不會動）
        while (opModeInInit()) {
            follower.update();
            telemetry.addLine(isPinpointReady() ? "Ready" : "Pinpoint 尚未就緒，先不要按 START");
            addTelemetry();
            telemetry.update();
        }

        // 3-3 開始：重設起點、進入狀態機
        follower.setPose(startPose);
        setPathState(0);

        // 3-4 主迴圈：定位 / 控制 → Pinpoint 檢查 → 狀態機 → 存位置 → telemetry
        while (opModeIsActive()) {
            follower.update();
            checkPinpoint();
            autonomousPathUpdate();
            savePoseForTeleOp();
            addTelemetry();
            telemetry.update();
        }

        follower.stop();
    }

    // =====================================================================
    // 4. 路徑建立
    // =====================================================================

    private void buildPaths() {
        // 4-1 直線，朝向維持 0
        scorePath = line(startPose, scorePose).constant(startPose.heading());

        // 4-2 直線，朝向從 0 線性轉到 90°（swerve 可以邊走邊轉）
        pickupPath = line(scorePose, pickupPose).linear(scorePose, pickupPose);

        // 4-3 貝茲曲線回起點，朝向從 90° 轉回 0
        returnPath = curve(pickupPose, curveControl, startPose).linear(pickupPose, startPose);
    }

    // =====================================================================
    // 5. 狀態機
    // =====================================================================

    // * 奇數狀態 = 跑路徑中（等到點），偶數狀態（0 除外）= 到點後等待（等計時器）
    // * 計時器在「到點」那一刻才歸零，所以等待時間一定是到點後算起
    private void autonomousPathUpdate() {
        switch (pathState) {
            case 0: // 5-1 出發去得分點
                follower.follow(scorePath);
                setPathState(1);
                break;

            case 1: // 5-2 等到達得分點
                if (pathFinished()) {
                    setPathState(2);
                }
                break;

            case 2: // 5-3 在得分點停 kArrivePauseSec（TODO: 這裡放得分動作）
                if (stateTimer.seconds() > kArrivePauseSec) {
                    follower.follow(pickupPath);
                    setPathState(3);
                }
                break;

            case 3: // 5-4 等到達拿取點
                if (pathFinished()) {
                    setPathState(4);
                }
                break;

            case 4: // 5-5 在拿取點停 kArrivePauseSec（TODO: 這裡放拿取動作）
                if (stateTimer.seconds() > kArrivePauseSec) {
                    follower.follow(returnPath);
                    setPathState(5);
                }
                break;

            case 5: // 5-6 回到起點，結束
                if (pathFinished()) {
                    setPathState(kStateDone);
                }
                break;

            default: // 結束 / 中止：不再下新路徑（結束時終點是否 hold 由 follower.holdEnd 決定）
                break;
        }
    }

    /**
     * 這段路徑算不算跑完：Pedro 回報 !isBusy，或超過 kPathTimeoutSec
     * ! 逾時只代表「不再等」，車子不一定在終點；Follower 仍在 FOLLOW，下一段 follow() 會直接接手
     */
    private boolean pathFinished() {
        if (!follower.isBusy()) return true;
        if (stateTimer.seconds() > kPathTimeoutSec) {
            pathTimeoutCount++;
            return true;
        }
        return false;
    }

    /** 切換狀態並重設計時器 */
    private void setPathState(int state) {
        pathState = state;
        stateTimer.reset();
    }

    // =====================================================================
    // 6. Pinpoint 檢查與 Auto → TeleOp 位置交接
    // =====================================================================

    /** 這圈 Pinpoint 是否 READY（找不到裝置算不 READY） */
    private boolean isPinpointReady() {
        return pinpoint != null && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    /**
     * Pinpoint 掉線檢查（每圈呼叫，跟 Swerve_PoseAuto 同規則）
     * * 連續 kPinpointFaultSamples 圈不是 READY 才判定，單一圈 I2C 異常不會結束 Auto
     * ! 掉線後位置不可信（重新上電會變 (0, 0, 0°)），繼續追路徑會往錯的方向猛衝，所以直接停車
     */
    private void checkPinpoint() {
        boolean wasFaulted = pinpointWatchdog.isFaulted();
        boolean faulted = pinpointWatchdog.update(isPinpointReady());
        if (faulted && !wasFaulted) {
            // 6-1 剛判定掉線：Follower 改 IDLE，下一圈 update() 起每圈都會呼叫 drivetrain.stop()
            follower.stop();
            setPathState(kStateAborted);
        }
    }

    /**
     * Pinpoint 正常時才存位置給 TeleOp
     * ! Pedro 是 in / rad，PoseStorage 是 m / rad，x、y 要先換成公尺
     * ! 本場判定掉線後就不再存，保留最後一筆正常的值
     */
    private void savePoseForTeleOp() {
        // 6-2 已判定掉線，或這圈不是 READY → 不存
        if (pinpointWatchdog.isFaulted() || !isPinpointReady()) return;

        // 6-3 位置讀到 NaN / 無限大 → 這圈不存
        Pose pose = follower.pose();
        if (!isFinite(pose.x()) || !isFinite(pose.y()) || !isFinite(pose.heading())) return;

        // 6-4 in → m，朝向本來就是 rad
        PoseStorage.save(new Pose2d(
                DistanceUnit.INCH.toMeters(pose.x()),
                DistanceUnit.INCH.toMeters(pose.y()),
                pose.heading()));
    }

    /** 不是 NaN 也不是無限大 */
    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    // =====================================================================
    // 7. Telemetry
    // =====================================================================

    private void addTelemetry() {
        Pose pose = follower.pose();
        if (pathState == kStateAborted) {
            telemetry.addLine("Pinpoint 掉線，Auto 已停止（不再存位置給 TeleOp）");
        }
        telemetry.addData("State", pathState);
        telemetry.addData("Busy", follower.isBusy());
        telemetry.addData("Pose", "x=%.1f in, y=%.1f in, h=%.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Pinpoint", pinpoint == null ? "找不到" : pinpoint.getDeviceStatus().name());
        telemetry.addData("Pinpoint 連續異常", "%d / %d", pinpointWatchdog.getBadCount(),
                AutoConstants.kPinpointFaultSamples);
        telemetry.addData("路徑逾時段數", pathTimeoutCount);
    }
}
