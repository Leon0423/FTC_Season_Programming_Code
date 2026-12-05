package org.firstinspires.ftc.teamcode.pathing;

import org.firstinspires.ftc.teamcode.swerve.swerveutil.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.Pose2d;

/** Adapter-backed backend reserved for a Pedro Pathing release integration. */
public final class PedroFollowerBackend implements PathFollowerBackend {
    private final PedroCommandAdapter adapter;

    public PedroFollowerBackend(PedroCommandAdapter adapter) {
        if (adapter == null) {
            throw new IllegalArgumentException("Pedro adapter is required");
        }
        this.adapter = adapter;
    }

    @Override
    public void follow(PathSequence path) {
        adapter.follow(path);
    }

    @Override
    public void update(Pose2d pose, Pose2d velocity, double dtSeconds) {
        adapter.update(pose, velocity, dtSeconds);
    }

    @Override
    public ChassisSpeeds getRobotRelativeCommand() {
        return adapter.getRobotRelativeCommand();
    }

    @Override
    public boolean isBusy() {
        return adapter.isBusy();
    }

    @Override
    public boolean isFinished() {
        return adapter.isFinished();
    }

    @Override
    public boolean isTimedOut() {
        return adapter.isTimedOut();
    }

    @Override
    public double getProgress() {
        return adapter.getProgress();
    }

    @Override
    public void setHoldEnd(boolean holdEnd) {
        adapter.setHoldEnd(holdEnd);
    }

    @Override
    public boolean isHoldingEnd() {
        return adapter.isHoldingEnd();
    }

    @Override
    public void stop() {
        adapter.stop();
    }
}
