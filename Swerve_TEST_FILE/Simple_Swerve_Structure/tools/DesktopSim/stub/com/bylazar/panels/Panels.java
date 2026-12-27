package com.bylazar.panels;

/** 電腦模擬用的假 Panels：永遠沒有人開網頁，PanelsView 就不會送資料 */
public final class Panels {
    public static final Panels INSTANCE = new Panels();

    public int getClientsCount() { return 0; }
}
