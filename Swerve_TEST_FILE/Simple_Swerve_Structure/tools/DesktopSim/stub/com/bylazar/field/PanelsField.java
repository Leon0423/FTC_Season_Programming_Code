package com.bylazar.field;

/** 電腦模擬用的假 Panels：全部不做事 */
public final class PanelsField {
    public static final PanelsField INSTANCE = new PanelsField();
    private final FieldManager field = new FieldManager();
    private final Presets presets = new Presets();

    public FieldManager getField() { return field; }
    public Presets getPresets() { return presets; }

    public static final class Presets {
        public Object getPEDRO_PATHING() { return null; }
    }
}
