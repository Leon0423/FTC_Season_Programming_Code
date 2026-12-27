package org.firstinspires.ftc.teamcode.state;

import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

/**
 * 射球前的等待 State：飛輪到速、砲台瞄準後立刻往下走
 *
 * * 早就準備好的話不會多花時間；超過逾時（預設 800 ms）也會往下走，不會讓自動卡住
 */
public class WaitForShooter extends StateObject {
    private static final double DEFAULT_TIMEOUT_MS = 800.0;
    private static final double TOLERANCE_DEG = 3.0;

    public WaitForShooter() {
        this(DEFAULT_TIMEOUT_MS);
    }

    public WaitForShooter(double timeoutMs) {
        this.timeoutMsec = Math.max(0.0, timeoutMs);
    }

    /** 飛輪與砲台是否都準備好（手動射球也用這個） */
    public static boolean isReady() {
        return Flywheel.getInstance().isAtSpeed() && Turret.getInstance().isAtTarget(TOLERANCE_DEG);
    }

    @Override
    public void Init(double timestamp) {
    }

    @Override
    public void Loop(double timestamp, double deltaTime) {
    }

    @Override
    public boolean IsDone(double timestamp) {
        return isReady();
    }
}
