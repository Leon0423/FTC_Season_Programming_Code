package org.firstinspires.ftc.teamcode.opmode.auto;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.WaitForMillisecond;
import org.firstinspires.ftc.teamcode.opmode.util.AutoBase;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.state.IntakeMode;
import org.firstinspires.ftc.teamcode.state.To;
import org.firstinspires.ftc.teamcode.subsystem.Intake;

public class ExampleAuto extends AutoBase {

    @Override
    public OpModeStorage.Team setTeam() {
        return OpModeStorage.Team.Red;
    }

    @Override
    public Pose startPose() {
        return new Pose(0, 0, 0);
    }

    @Override
    public StateObject entryState() {
        return new To(new Pose(24, 24, 0));
    }

    @Override
    public StateObject stateChain(StateObject entryState) {
        return entryState
                .Then(new WaitForMillisecond(100), new IntakeMode(Intake.Mode.SHOOT))
                .Then(new IntakeMode(Intake.Mode.IDLE));
    }
}
