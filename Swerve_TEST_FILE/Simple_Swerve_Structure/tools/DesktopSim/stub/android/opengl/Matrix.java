package android.opengl;

/**
 * 電腦模擬用的假 Android 類別：FTC SDK 換算 Control Hub 安裝方向時會呼叫，全部不做事
 * ! 所以模擬器查不出 kControlHubLogoFacing、kControlHubUsbFacing 填錯，要在實車上轉 90° 確認
 */
public final class Matrix {
    private Matrix() {
    }

    public static void setIdentityM(float[] m, int offset) { }
    public static void setRotateM(float[] m, int offset, float deg, float x, float y, float z) { }
    public static void multiplyMM(float[] out, int outOffset, float[] a, int aOffset, float[] b, int bOffset) { }
}
