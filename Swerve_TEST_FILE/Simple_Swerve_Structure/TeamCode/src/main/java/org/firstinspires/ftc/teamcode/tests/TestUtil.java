package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 測試 OpMode 共用工具
 *
 * 檔案分區：
 *   1. 常數
 *   2. 工具方法
 */
public final class TestUtil {

    // =====================================================================
    // 1. 常數
    // =====================================================================

    // * 選 pod 的順序：0 ~ 3 對應 DriveConstants.kAllPods（FL, FR, BL, BR），4 = 四顆一起
    public static final int kAllIndex = 4;

    private TestUtil() {
    }

    // =====================================================================
    // 2. 工具方法
    // =====================================================================

    /** pod 代號 → Constants 變數名稱開頭（例如 "FL" → "kFrontLeft"） */
    public static String constPrefix(String podName) {
        switch (podName) {
            case "FL": return "kFrontLeft";
            case "FR": return "kFrontRight";
            case "BL": return "kBackLeft";
            case "BR": return "kBackRight";
            default:   return "k" + podName;
        }
    }

    /** 選擇索引顯示文字（0 ~ 3 = pod 名稱，4 = ALL） */
    public static String selectName(int index, String[] podNames) {
        return index == kAllIndex ? "ALL（四顆）" : podNames[index];
    }

    /** 選擇索引往前 / 往後循環（0 ~ 4） */
    public static int cycle(int index, int step) {
        return ((index + step) % (kAllIndex + 1) + (kAllIndex + 1)) % (kAllIndex + 1);
    }

    /** 這顆 pod 是否在目前選擇範圍內 */
    public static boolean isSelected(int selectIndex, int podIndex) {
        return selectIndex == kAllIndex || selectIndex == podIndex;
    }

    /** Bulk read 自動快取 */
    public static void enableBulkRead(HardwareMap hardwareMap) {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }
}
