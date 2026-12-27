package com.qualcomm.robotcore.eventloop.opmode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeServices;

/**
 * 替 Driver Station 按 INIT / START / STOP：直接用 SDK 自己的流程，OpMode 跟在車上一樣跑在自己的執行緒
 * ! 一定要放在 SDK 的這個 package：INIT、START 這些方法沒有公開，同一個 package 才呼叫得到
 */
public final class OpModeDriver {
    private final OpMode opMode;

    public OpModeDriver(OpMode opMode, HardwareMap hardwareMap, Telemetry telemetry, OpModeServices services) {
        this.opMode = opMode;
        opMode.hardwareMap = hardwareMap;
        opMode.telemetry = telemetry;
        opMode.gamepad1 = new Gamepad();
        opMode.gamepad2 = new Gamepad();
        opMode.internalOpModeServices = services;
    }

    public void init() {
        opMode.internalInit();
    }

    public void start() {
        opMode.internalStart();
    }

    /** SDK 每圈做的事：更新手把 */
    public void update(Gamepad gamepad1, Gamepad gamepad2) {
        opMode.newGamepadDataAvailable(gamepad1, gamepad2);
        opMode.internalOnEventLoopIteration();
    }

    /** 只送出要求，不等它停：SDK 的 internalStop() 會等，等的時候模擬時間不會走，車子就不會滑行 */
    public void requestStop() {
        if (opMode.stopRequested) return;
        opMode.stopRequested = true;
        opMode.internalOnStopRequested();
    }

    public boolean isFinished() {
        return opMode.opModeThreadFinished;
    }

    /** OpMode 丟出來的錯誤；沒有就是 null */
    public Throwable getError() {
        return opMode.exception != null ? opMode.exception : opMode.noClassDefFoundError;
    }

    /** 確定跑完之後呼叫，關掉它的執行緒 */
    public void close() {
        opMode.executorService.shutdownNow();
    }
}
