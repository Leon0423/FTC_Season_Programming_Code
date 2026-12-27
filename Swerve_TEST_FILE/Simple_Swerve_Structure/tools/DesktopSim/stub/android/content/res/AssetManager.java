package android.content.res;

import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;

/** 電腦上的替身：直接讀 TeamCode/src/main/assets 裡的檔案（資料夾由系統屬性 sim.assets 指定） */
public class AssetManager {
    public InputStream open(String name) throws IOException {
        return new FileInputStream(System.getProperty("sim.assets", "assets") + "/" + name);
    }
}
