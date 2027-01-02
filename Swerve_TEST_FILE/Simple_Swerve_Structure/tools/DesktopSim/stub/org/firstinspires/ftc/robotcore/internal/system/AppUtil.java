package org.firstinspires.ftc.robotcore.internal.system;

import android.app.Application;

import java.io.File;

/** 電腦模擬用的替身：真的那一份一載入就要用到手機的儲存空間 */
public final class AppUtil {
    /** 機器上是 /sdcard/FIRST */
    public static final File FIRST_FOLDER = new File(System.getProperty("sim.data", System.getProperty("java.io.tmpdir") + "/desktopsim"));
    /** 用這個代碼結束 = 換車了，開它的人（Hub、run.ps1）要再開一次 */
    public static final int kRestartExitCode = 75;
    private static final Application kApplication = new Application();
    private static final AppUtil kInstance = new AppUtil();

    private AppUtil() {
    }

    public static AppUtil getInstance() {
        return kInstance;
    }

    /** 機器上是重開 Robot Controller app；晚一點才結束，網頁才收得到回答 */
    public void restartApp(int exitCode) {
        new Thread(() -> {
            try {
                Thread.sleep(300);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            System.exit(kRestartExitCode);
        }).start();
    }

    public static Application getDefContext() {
        return kApplication;
    }
}
