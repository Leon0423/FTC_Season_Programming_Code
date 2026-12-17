package org.firstinspires.ftc.teamcode.tests;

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
}
