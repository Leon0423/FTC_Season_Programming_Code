package org.firstinspires.ftc.teamcode.Swerve;

/**
 * 2D 向量加速度限制器（平移搖桿用）：只限制「加速」，煞車與換方向立刻生效
 *
 *   * 方向：每圈直接用搖桿的方向，不做漸變（即刻轉彎）
 *   * 長度（速度大小）：
 *       - 變小（放開搖桿、收油）→ 立刻變成搖桿值，不拖時間（即刻停車）
 *       - 變大 → 從「目前速度在新方向上的分量」開始，每秒最多加 rate
 *         · 同方向加速：照常 0 → 全速 = 1 / rate 秒
 *         · 反向（往前全速 → 拉到往後）：分量 = 0，先立刻停，再往後加速
 *         · 轉 90°：分量 = 0，新方向從 0 加速，不會帶著舊速度側滑
 *
 *   不依賴 FTC SDK（dt 由呼叫端傳入），SwerveJoystickCmd 和 DesktopSim 共用。
 *
 *   起步對齊（holdMagnitude = true，見 3-4）：
 *     輪子還沒轉到新方向時，速度向量的長度不再變大（方向照常跟搖桿）
 *     * 停車後換 90° 方向起步：輪子轉到位前只用很小的速度「瞄準」，對準後才開始加速
 *     * 不這樣做的話，限制器照樣加速，輪子邊轉邊推，前半段會往舊方向推 → 路線變圓弧
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 計算 / 重設（含起步對齊）
 *   4. 取值
 *   5. 工具方法（搖桿向量長度限制在 1）
 */
public class VectorSlewRateLimiter {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private final double rateUnitsPerSec;   // 單位：搖桿值 / 秒（向量長度每秒最多變化多少）
    private double x = 0.0;                 // 目前輸出（往前，-1 ~ 1）
    private double y = 0.0;                 // 目前輸出（往左，-1 ~ 1）

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /** @param rateUnitsPerSec 向量長度每秒最多「增加」多少（0 到全速的時間 = 1 / 此值；減速不受限） */
    public VectorSlewRateLimiter(double rateUnitsPerSec) {
        this.rateUnitsPerSec = rateUnitsPerSec;
    }

    // =====================================================================
    // 3. 計算 / 重設
    // =====================================================================

    /**
     * 讓輸出往 (targetX, targetY) 靠近：減速 / 換方向立刻到位，加速每圈最多 rate × dt
     *
     * @param dtSec 單位 s：距離上次呼叫的時間（≤ 0 時輸出不變）
     */
    public void calculate(double targetX, double targetY, double dtSec) {
        calculate(targetX, targetY, dtSec, false);
    }

    /**
     * 同上，多一個「起步對齊」選項
     *
     * @param holdMagnitude true = 輪子還沒對準：向量長度不可超過 max(上一圈長度, 一步)
     *                      （至少留一步，從 0 起步時輪子才收得到新方向，不會卡死在 0）
     */
    public void calculate(double targetX, double targetY, double dtSec, boolean holdMagnitude) {
        double prevMag = Math.hypot(x, y);
        step(targetX, targetY, dtSec);

        // 3-4 起步對齊：只限制長度變大，變小（煞車）照常立刻生效
        if (holdMagnitude) {
            double maxMag = Math.max(prevMag, rateUnitsPerSec * Math.max(0.0, dtSec));
            double mag = Math.hypot(x, y);
            if (mag > maxMag) {
                x *= maxMag / mag;
                y *= maxMag / mag;
            }
        }
    }

    /** 3-0 一般的向量限制（不含起步對齊）：只限加速 */
    private void step(double targetX, double targetY, double dtSec) {
        // 3-1 這一圈允許加多少速度
        double maxStep = rateUnitsPerSec * Math.max(0.0, dtSec);

        // 3-2 放開搖桿 → 立刻歸零
        double targetMag = Math.hypot(targetX, targetY);
        if (targetMag < 1e-9) {
            x = 0.0;
            y = 0.0;
            return;
        }

        // 3-3 方向直接用搖桿方向；長度 = min(搖桿長度, 目前速度在新方向的分量 + maxStep)
        // * 分量用 max(0, ·)：反向時不能帶著舊速度往回衝，先停再加速
        double ux = targetX / targetMag;
        double uy = targetY / targetMag;
        double carriedMag = Math.max(0.0, x * ux + y * uy);
        double mag = Math.min(targetMag, carriedMag + maxStep);
        x = ux * mag;
        y = uy * mag;
    }

    /** 輸出歸零（OpMode 開始時呼叫，避免一開始就有速度） */
    public void reset() {
        x = 0.0;
        y = 0.0;
    }

    // =====================================================================
    // 4. 取值
    // =====================================================================

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    // =====================================================================
    // 5. 工具方法
    // =====================================================================

    /**
     * 向量長度超過 1 就等比例縮回 1（方向不變）
     * ! 手把斜推常輸出 (0.9, 0.9)，長度 ≈ 1.27：不縮的話低速檔斜走會比直走快約 27%
     *
     * @return {x, y}
     */
    public static double[] clampToUnitCircle(double x, double y) {
        double mag = Math.hypot(x, y);
        if (mag <= 1.0) return new double[]{x, y};
        return new double[]{x / mag, y / mag};
    }
}
