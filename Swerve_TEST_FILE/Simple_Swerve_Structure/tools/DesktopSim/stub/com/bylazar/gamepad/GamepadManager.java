package com.bylazar.gamepad;

import com.qualcomm.robotcore.hardware.Gamepad;

/** 電腦模擬用的假 Panels：沒有網頁手把可以合併，直接用原本的 */
public final class GamepadManager {
    public Gamepad asCombinedFTCGamepad(Gamepad gamepad) { return gamepad; }
}
