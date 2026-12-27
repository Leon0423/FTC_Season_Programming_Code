package org.firstinspires.ftc.robotcore.internal.system;

import android.app.Application;

/** 電腦模擬用的替身：真的那一份一載入就要用到手機的儲存空間；這裡只有 OpObject 用到的部分 */
public final class AppUtil {
    private static final Application kApplication = new Application();

    private AppUtil() {
    }

    public static Application getDefContext() {
        return kApplication;
    }
}
