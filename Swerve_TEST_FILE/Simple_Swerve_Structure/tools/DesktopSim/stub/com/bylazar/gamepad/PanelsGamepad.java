package com.bylazar.gamepad;

/** 電腦模擬用的假 Panels：沒有網頁手把，只有 DesktopSim 的手把 */
public final class PanelsGamepad {
    public static final PanelsGamepad INSTANCE = new PanelsGamepad();
    private final GamepadManager manager = new GamepadManager();

    public GamepadManager getFirstManager() { return manager; }
    public GamepadManager getSecondManager() { return manager; }
}
