package android.content;

import android.content.res.AssetManager;

/** 電腦模擬用的假 Android 類別：只有 SwerveModule、SwerveTuner、OpObject 用到的部分 */
public abstract class Context {
    public static final int MODE_PRIVATE = 0;

    public abstract SharedPreferences getSharedPreferences(String name, int mode);

    public ClassLoader getClassLoader() {
        return Context.class.getClassLoader();
    }

    public String getPackageCodePath() {
        return "";
    }

    public AssetManager getAssets() {
        return new AssetManager();
    }
}
