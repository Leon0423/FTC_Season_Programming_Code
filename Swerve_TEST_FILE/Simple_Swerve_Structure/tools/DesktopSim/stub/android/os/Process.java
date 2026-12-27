package android.os;

/** 電腦模擬用的假 Android 類別：SDK 開 OpMode 的執行緒時會查編號 */
public final class Process {
    private Process() {
    }

    public static int myTid() {
        return System.identityHashCode(Thread.currentThread());
    }
}
