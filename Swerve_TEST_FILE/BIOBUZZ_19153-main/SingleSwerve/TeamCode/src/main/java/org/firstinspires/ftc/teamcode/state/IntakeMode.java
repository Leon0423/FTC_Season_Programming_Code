package org.firstinspires.ftc.teamcode.state;

import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.subsystem.Intake;

public class IntakeMode extends StateObject {
    private final Intake.Mode mode;

    public IntakeMode(Intake.Mode mode) {
        this.mode = mode;
    }

    @Override
    public void Init(double timestamp) {
        Intake.setMode(mode);
    }

    @Override
    public void Loop(double timestamp, double deltaTime) {
    }

    @Override
    public boolean IsDone(double timestamp) {
        return true;
    }
}
