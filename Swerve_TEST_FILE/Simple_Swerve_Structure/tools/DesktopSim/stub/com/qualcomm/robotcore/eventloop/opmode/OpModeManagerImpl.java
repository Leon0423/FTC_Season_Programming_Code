package com.qualcomm.robotcore.eventloop.opmode;

import com.qualcomm.robotcore.robocol.TelemetryMessage;

/** 電腦模擬用的替身：真的那一份要有手機畫面才能載入；SDK 的 Telemetry 只用到這一個方法，內容跟原本一樣 */
public final class OpModeManagerImpl {
    private OpModeManagerImpl() {
    }

    public static void updateTelemetryNow(OpMode opMode, TelemetryMessage telemetry) {
        opMode.internalUpdateTelemetryNow(telemetry);
    }
}
