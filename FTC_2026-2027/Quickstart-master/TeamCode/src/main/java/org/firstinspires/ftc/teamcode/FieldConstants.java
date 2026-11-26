package org.firstinspires.ftc.teamcode;
/**
 * BIOBUZZ 2026-2027 Field Constants
 * 單位: 英寸 (inches)，原點: 場地中心。
 * X+ = 右 (從觀眾視角)，Y+ = 遠離觀眾；這是場地固定座標，不會隨機器起始位置平移。
 *
 * Pinpoint 的 START_X/START_Y 必須把機器目前位置放進同一個座標系，才能用
 * targetX - robotX、targetY - robotY 算出正確的距離與方位。換句話說，籃框不是
 * 根據起始位置重新定義；起始位置只是 Pinpoint 在這張固定地圖上的定位。
 *
 * 已知數值來源: Competition Manual TU09, Section 9
 * TODO 標記的座標: 從 CAD 量取
 *   https://ftc-resources.firstinspires.org/ftc/archive/2027/field/field-cad
 */
public final class FieldConstants {

    // ── 場地邊界 ─────────────────────────────────────────────────────
    public static final double FIELD_HALF    = 72.0;   // 144" / 2

    // ── HIVE 結構 (Section 9.6) ──────────────────────────────────────
    // Frame: 49.46" 寬 x 38.95" 深，置於場地中心
    // 轉軸高度: 43.95" above tiles（兩個 HIVE 各一個轉軸）
    public static final double HIVE_PIVOT_H  = 43.95;  // 轉軸高度 (in.)
    public static final double CELL_HALF_SPAN = 9.4;   // 18.8" / 2，Cell 到轉軸距離

    // RED HIVE 轉軸。座標是相對場地中心的絕對位置，不是機器相對位置。
    // ⚠ TODO: X, Y 從 CAD 量取；下列為估算值，正式使用前要以官方 CAD/實測更新。
    public static final double RED_PIVOT_X   = -13.0;
    public static final double RED_PIVOT_Y   =   0.0;

    // 兩個 Cell 分別在轉軸兩側 ±9.4"（沿場地 Y 軸）。
    // Active Cell 切換：對該 HIVE 偵測到 TIP 後，TurretAiming 讓 A/B 互換。
    // A 是 pivot 的場地 Y+ 側；B 是 pivot 的場地 Y- 側。
    public static final double[] RED_CELL_A  = { RED_PIVOT_X,  RED_PIVOT_Y + CELL_HALF_SPAN };
    public static final double[] RED_CELL_B  = { RED_PIVOT_X,  RED_PIVOT_Y - CELL_HALF_SPAN };

    // BLUE HIVE 轉軸。新 TeleOp 會比較 RED_CELL 與 BLUE_CELL 的距離，
    // 因此機器跨過中線後可以自動選擇較近的 HIVE；若規則只允許單一目標，
    // 可在該 TeleOp 將 AUTO_SELECT_NEAREST_HIVE 改成 false。
    // ⚠ TODO: X, Y 從 CAD 量取；下列為估算值，正式使用前要以官方 CAD/實測更新。

    public static final double BLUE_PIVOT_X  = +13.0;
    public static final double BLUE_PIVOT_Y  =   0.0;

    // 同樣地，A 是場地 Y+ 側；B 是場地 Y- 側。這兩組是籃框的固定絕對座標。
    public static final double[] BLUE_CELL_A = { BLUE_PIVOT_X, BLUE_PIVOT_Y + CELL_HALF_SPAN };
    public static final double[] BLUE_CELL_B = { BLUE_PIVOT_X, BLUE_PIVOT_Y - CELL_HALF_SPAN };

    // ── FLOWER (Section 9.7) ──────────────────────────────────────────
    // 開口高度 21.5"，共 4 個，固定在周圍牆壁
    // ⚠ TODO: 全部從 CAD 量取
    public static final double FLOWER_HEIGHT = 21.5;
    public static final double[] FLOWER_1    = { -48.0, -48.0 };
    public static final double[] FLOWER_2    = { -48.0, +48.0 };
    public static final double[] FLOWER_3    = { +48.0, +48.0 };
    public static final double[] FLOWER_4    = { +48.0, -48.0 };
}
