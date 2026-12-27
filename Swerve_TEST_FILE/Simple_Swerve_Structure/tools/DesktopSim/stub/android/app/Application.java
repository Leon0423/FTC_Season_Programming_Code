package android.app;

import android.content.Context;
import android.content.SharedPreferences;

/** 電腦模擬用的假 Android 類別：SDK 的 RobotLog 載入時需要有這個類別 */
public class Application extends Context {
    @Override
    public SharedPreferences getSharedPreferences(String name, int mode) {
        return null;
    }
}
