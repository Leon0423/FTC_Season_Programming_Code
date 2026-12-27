package com.bylazar.telemetry;

/** 電腦模擬用的假 Panels：全部不做事 */
public final class PanelsTelemetry {
    public static final PanelsTelemetry INSTANCE = new PanelsTelemetry();
    private final TelemetryManager telemetry = new TelemetryManager();

    public TelemetryManager getTelemetry() { return telemetry; }
}
