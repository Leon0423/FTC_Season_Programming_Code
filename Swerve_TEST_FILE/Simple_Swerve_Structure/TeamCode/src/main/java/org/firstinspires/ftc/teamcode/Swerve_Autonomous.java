package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Swerve 自動（Pedro Pathing）
 *
 *   座標：英寸 / rad，x 往前、y 往左、逆時針為正（以 setPose 的起點為準）
 *   流程：狀態機，每段路徑跑完（!isBusy）才進下一段
 *   ⚠ 不要在這裡建 SwerveSubsystem（會搶 Pinpoint）
 *
 * 檔案分區：
 *   1. 欄位：Follower / 狀態
 *   2. 欄位：位置點
 *   3. 主流程 runOpMode
 *   4. 路徑建立
 *   5. 狀態機
 *   6. Telemetry
 */
@Autonomous(name = "Swerve_Autonomous", group = "Swerve")
public class Swerve_Autonomous extends LinearOpMode {

    // =====================================================================
    // 1. 欄位：Follower / 狀態
    // =====================================================================

    private Follower follower;
    private int pathState = 0;                          // 狀態機目前步驟
    private final ElapsedTime stateTimer = new ElapsedTime(); // 進入目前步驟後經過的時間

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
        buildPaths();

        // 3-2 等待開始（init 期間持續更新定位，方便看 telemetry）
        while (opModeInInit()) {
            follower.update();
            telemetry.addLine("Ready");
            addTelemetry();
            telemetry.update();
        }

        // 3-3 開始：重設起點、進入狀態機
        follower.setPose(startPose);
        setPathState(0);

        while (opModeIsActive()) {
            follower.update();
            autonomousPathUpdate();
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

    private void autonomousPathUpdate() {
        switch (pathState) {
            case 0: // 5-1 出發去得分點
                follower.follow(scorePath);
                setPathState(1);
                break;

            case 1: // 5-2 到得分點後停 1 秒（TODO: 這裡放得分動作）
                if (!follower.isBusy() && stateTimer.seconds() > 1.0) {
                    follower.follow(pickupPath);
                    setPathState(2);
                }
                break;

            case 2: // 5-3 到拿取點後停 1 秒（TODO: 這裡放拿取動作）
                if (!follower.isBusy() && stateTimer.seconds() > 1.0) {
                    follower.follow(returnPath);
                    setPathState(3);
                }
                break;

            case 3: // 5-4 回到起點，結束
                if (!follower.isBusy()) {
                    setPathState(-1);
                }
                break;

            default: // 結束：不再下新路徑（終點是否 hold 由 follower.holdEnd 決定）
                break;
        }
    }

    /** 切換狀態並重設計時器 */
    private void setPathState(int state) {
        pathState = state;
        stateTimer.reset();
    }

    // =====================================================================
    // 6. Telemetry
    // =====================================================================

    private void addTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("State", pathState);
        telemetry.addData("Busy", follower.isBusy());
        telemetry.addData("Pose", "x=%.1f in, y=%.1f in, h=%.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }
}
