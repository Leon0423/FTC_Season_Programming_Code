package android.content;

/** 電腦模擬用的假 Android 類別：只有 SwerveModule 用到的部分 */
public interface SharedPreferences {
    boolean contains(String key);

    float getFloat(String key, float defaultValue);

    Editor edit();

    interface Editor {
        Editor putFloat(String key, float value);

        Editor remove(String key);

        boolean commit();
    }
}
