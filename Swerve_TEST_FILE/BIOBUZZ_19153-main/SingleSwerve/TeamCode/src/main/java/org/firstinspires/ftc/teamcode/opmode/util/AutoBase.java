package org.firstinspires.ftc.teamcode.opmode.util;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateMachine;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.Drivetrain;

import java.util.Locale;

public abstract class AutoBase extends OpObject {
    protected StateMachine stateMachine;
    protected StateObject entryState;
    private TelemetryManager panelsTelemetry;
    private boolean started = false;

    @Override
    public void Init() {
        OpModeStorage.team = setTeam();
        stateMachine = new StateMachine();
        entryState = entryState();
        RegisterBehavior(stateMachine);
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        started = false;
    }

    @Override
    public void Start() {
        Follower follower = Drivetrain.getInstance().getFollower();
        if (follower != null) {
            follower.setPose(startPose());
        }
        started = true;
        stateChain(entryState);
        stateMachine.Run(entryState);
    }

    @Override
    public void Loop() {
        if (!Debug.isLogCycle() || panelsTelemetry == null) {
            return;
        }
        Follower follower = Drivetrain.getInstance().getFollower();
        if (follower != null) {
            Pose p = follower.pose();
            panelsTelemetry.addData("poseX", String.format(Locale.US, "%.2f", p.x()));
            panelsTelemetry.addData("poseY", String.format(Locale.US, "%.2f", p.y()));
            panelsTelemetry.addData("headingDeg", String.format(Locale.US, "%.1f", Math.toDegrees(p.heading())));
        }
        panelsTelemetry.addData("state", getClass().getSimpleName());
        panelsTelemetry.addData("batteryVolts", String.format(Locale.US, "%.2f", Constants.getBatteryVolts()));
        panelsTelemetry.update();
    }

    @Override
    public void Stop() {
        stateMachine = null;
        entryState = null;
        Follower follower = Drivetrain.getInstance().getFollower();
        // * 沒按 START 就停止的話，定位還沒設起點，不可存
        if (started && follower != null) {
            OpModeStorage.lastPose = follower.pose();
        }
    }

    public abstract OpModeStorage.Team setTeam();
    public abstract Pose startPose();
    public abstract StateObject entryState();
    public abstract StateObject stateChain(StateObject entryState);
}
