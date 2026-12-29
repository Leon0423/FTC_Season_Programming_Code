package org.firstinspires.ftc.robotcore.internal.system;

import android.app.Application;

import java.io.File;

/** 電腦模擬用的替身：真的那一份一載入就要用到手機的儲存空間 */
public final class AppUtil {
    /** 機器上是 /sdcard/FIRST */
    public static final File FIRST_FOLDER = new File(System.getProperty("sim.data", System.getProperty("java.io.tmpdir") + "/desktopsim"));
    private static final Application kApplication = new Application();

    private AppUtil() {
    }

    public static Application getDefContext() {
        return kApplication;
    }
}
