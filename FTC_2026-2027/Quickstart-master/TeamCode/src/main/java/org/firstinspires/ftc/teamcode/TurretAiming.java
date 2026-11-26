package org.firstinspires.ftc.teamcode;

/**
 * 炮台自動瞄準核心邏輯。
 *
 * <p>這個類別不負責 Pinpoint 的起始定位，也不會把籃框座標依機器平移。它只接收
 * 已經放在 FieldConstants 固定座標系中的 robot/target 數字，算出砲台相對機器正前方
 * 應轉的角度。起始 pose 填錯時，錯誤會在呼叫端傳入的 robotX/robotY/robotH 出現。</p>
 *
 * 座標慣例 (需與 Pinpoint 設定一致):
 *   - 0° = 機器人朝 +Y 方向（場地「向前」）
 *   - 逆時針 = 正值
 *   - Pinpoint heading 0° 對應 math convention 90°
 *     → 轉換: headingMath = robotHeading + 90.0
 *
 * 如果 Pinpoint 設定 0° = +X (math convention)，
 * 則直接用 robotHeading，不需 +90°。
 */
public class TurretAiming {

    // ── HIVE TIP 計數 ─────────────────────────────────────────────────
    private int redTipCount  = 0;
    private int blueTipCount = 0;

    // ── 核心計算 ──────────────────────────────────────────────────────
    /**
     * @param robotX   機器人 X 位置 (in., 場地座標)
     * @param robotY   機器人 Y 位置 (in., 場地座標)
     * @param robotH   機器人朝向 (°, 場地座標，0° = 朝 +Y)
     * @param targetX  目標 X (in., 場地座標)
     * @param targetY  目標 Y (in., 場地座標)
     * @return 炮台需轉動的角度（相對機器人正前方，(-180, 180]；逆時針為正）
     */
    public double calcTurretAngle(
            double robotX, double robotY, double robotH,
            double targetX, double targetY) {

        // target 與 robot 必須使用同一個場地座標系，不能一個用 field、一個用 robot local。
        double dx = targetX - robotX;

        double dy = targetY - robotY;

        // 防止除零：距離過近不計算
        if (Math.hypot(dx, dy) < 0.5) return 0.0;

        // 目標在場地座標中的方位角（math convention: 0° = +X, CCW+）。
        double fieldBearing = Math.toDegrees(Math.atan2(dy, dx));

        // 機器人朝向轉換為 math convention
        // 若 Pinpoint 0° = +Y（機器人正前方），需 +90° 對齊
        double robotHMath   = robotH + 90.0;

        // 炮台相對角度：場地方位減去機器 heading，得到砲台相對機器正前方的角度。
        double turretAngle  = fieldBearing - robotHMath;

        // 正規化到 (-180, 180]
        turretAngle = ((turretAngle + 180) % 360 + 360) % 360 - 180;

        return turretAngle;
    }

    // ── 距離計算（用於射程補償）────────────────────────────────────────
    public double distanceTo(double rx, double ry, double tx, double ty) {
        // 這裡是水平面直線距離；呼叫端應傳入砲口座標，才能讓 RPM/射程計算更準。
        return Math.hypot(tx - rx, ty - ry);
    }

    // ── HIVE TIP 狀態追蹤 ─────────────────────────────────────────────
    /** 偵測到 RED HIVE TIP 時呼叫；下一次 RED target 會在 A/B 間切換。 */
    public void onRedHiveTip()  { redTipCount++;  }
    /** 偵測到 BLUE HIVE TIP 時呼叫；下一次 BLUE target 會在 A/B 間切換。 */
    public void onBlueHiveTip() { blueTipCount++; }

    /**
     * 取得目前 RED HIVE 的 active Cell。這些陣列是 FieldConstants 的固定絕對座標，
     * 不會因機器 start pose 改變。
     */

    public double[] getActiveRedCell() {
        return (redTipCount  % 2 == 0)
                ? FieldConstants.RED_CELL_A
                : FieldConstants.RED_CELL_B;
    }

    /** 取得目前 BLUE HIVE 的 active Cell；每次 Blue TIP 後 A/B 互換。 */
    public double[] getActiveBlueCell() {
        return (blueTipCount % 2 == 0)
                ? FieldConstants.BLUE_CELL_A
                : FieldConstants.BLUE_CELL_B;
    }

    /** 新一場 OpMode 開始時清除兩個 HIVE 的 TIP 計數，回到各自的 Cell A。 */
    public void reset() {
        redTipCount  = 0;
        blueTipCount = 0;
    }
}
