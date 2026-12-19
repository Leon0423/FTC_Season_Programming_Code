package org.firstinspires.ftc.teamcode.opmode.util;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateMachine;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.subsystem.Drivetrain;

import java.util.Locale;

public abstract class AutoBase extends OpObject {
    private static final long VOLTAGE_INTERVAL_NS = 250_000_000L;

    protected StateMachine stateMachine;
    protected StateObject entryState;
    private TelemetryManager panelsTelemetry;
    private VoltageSensor voltageSensor;
    private double cachedVolts = 12.0;
    private long lastVoltNs = 0L;

    @Override
    public void Init() {
        OpModeStorage.team = setTeam();
        stateMachine = new StateMachine();
        entryState = entryState();
        RegisterBehavior(stateMachine);
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        voltageSensor = null;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            voltageSensor = s;
            break;
        }
        lastVoltNs = 0L;
    }

    @Override
    public void Start() {
        Follower follower = Drivetrain.getInstance().getFollower();
        if (follower != null) {
            follower.setPose(startPose());
        }
        stateChain(entryState);
        stateMachine.Run(entryState);
    }

    @Override
    public void Loop() {
        if (!Debug.isLogCycle() || panelsTelemetry == null) {
            return;
        }
        long now = System.nanoTime();
        if (voltageSensor != null && now - lastVoltNs >= VOLTAGE_INTERVAL_NS) {
            lastVoltNs = now;
            double v = voltageSensor.getVoltage();
            if (Double.isFinite(v) && v > 0.5) {
                cachedVolts = v;
            }
        }
        Follower follower = Drivetrain.getInstance().getFollower();
        if (follower != null) {
            Pose p = follower.pose();
            panelsTelemetry.addData("poseX", String.format(Locale.US, "%.2f", p.x()));
            panelsTelemetry.addData("poseY", String.format(Locale.US, "%.2f", p.y()));
            panelsTelemetry.addData("headingDeg", String.format(Locale.US, "%.1f", Math.toDegrees(p.heading())));
        }
        panelsTelemetry.addData("state", getClass().getSimpleName());
        panelsTelemetry.addData("batteryVolts", String.format(Locale.US, "%.2f", cachedVolts));
        panelsTelemetry.update();
    }

    @Override
    public void Stop() {
        stateMachine = null;
        entryState = null;
        Follower follower = Drivetrain.getInstance().getFollower();
        if (follower != null) {
            OpModeStorage.autonomousEndPose = follower.pose();
        }
    }

    public abstract OpModeStorage.Team setTeam();
    public abstract Pose startPose();
    public abstract StateObject entryState();
    public abstract StateObject stateChain(StateObject entryState);
}
