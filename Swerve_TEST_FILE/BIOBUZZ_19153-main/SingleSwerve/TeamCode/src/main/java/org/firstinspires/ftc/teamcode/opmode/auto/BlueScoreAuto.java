package org.firstinspires.ftc.teamcode.opmode.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.WaitForMillisecond;
import org.firstinspires.ftc.teamcode.opmode.util.AutoBase;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.state.IntakeMode;
import org.firstinspires.ftc.teamcode.state.To;
import org.firstinspires.ftc.teamcode.state.WaitForShooter;
import org.firstinspires.ftc.teamcode.subsystem.Intake;

/**
 * 由 FTC #19153 自動路徑與動作規劃器自動產生
 * 預估總時間：約 9.0 秒（共 9 步）
 */
@Autonomous(name = "Blue_Score_Auto", group = "Auto")
public class BlueScoreAuto extends AutoBase {
    private static final PoseFactory p = PoseFactory.degrees();
    private static final Pose startPose = p.of(13.3, 64.3, 0.0);

    // 目標點位
    private static final Pose pose1 = p.of(64.3, 64.6, 0.0); // 前往點 1
    private static final Pose pose2 = p.of(37.8, 47.3, 0.0); // 前往點 2
    private static final Pose pose3 = p.of(59.9, 23.6, 0.0); // 前往點 3
    private static final Pose pose4 = p.of(12.6, -47.3, -90.0); // 前往點 4
    private static final Pose pose5 = p.of(24.1, -59.3, -90.0); // 前往點 5
    private static final Pose pose6 = p.of(55.9, -47.6, -90.0); // 前往點 6

    @Override
    public OpModeStorage.Team setTeam() {
        return OpModeStorage.Team.Blue;
    }

    @Override
    public Pose startPose() {
        return startPose;
    }

    @Override
    public StateObject entryState() {
        return new IntakeMode(Intake.Mode.INTAKE);
    }

    @Override
    public StateObject stateChain(StateObject entryState) {
        return entryState
                .Then(new To(pose1)) // #2 前往點 1
                .Then(new To(pose2)) // #3 前往點 2
                .Then(new WaitForShooter()) // #4 射球動作（等飛輪與砲台準備好）
                .Then( // #4 射球動作（送球射擊 400 ms）
                        new WaitForMillisecond(400),
                        new IntakeMode(Intake.Mode.SHOOT)
                )
                .Then(new IntakeMode(Intake.Mode.IDLE)) // #4 射球動作（結束待機）
                .Then(new To(p.of(37.0, 22.5, 0.0), pose3)) // #5 前往點 3
                .Then(new To(p.of(47.8, -43.6, 0.0), pose4)) // #6 前往點 4
                .Then(new WaitForShooter()) // #7 射球動作（等飛輪與砲台準備好）
                .Then( // #7 射球動作（送球射擊 200 ms）
                        new WaitForMillisecond(200),
                        new IntakeMode(Intake.Mode.SHOOT)
                )
                .Then(new IntakeMode(Intake.Mode.IDLE)) // #7 射球動作（結束待機）
                .Then(new To(p.of(24.7, -49.0, 0.0), pose5)) // #8 前往點 5
                .Then(new To(pose6)); // #9 前往點 6
    }
}
