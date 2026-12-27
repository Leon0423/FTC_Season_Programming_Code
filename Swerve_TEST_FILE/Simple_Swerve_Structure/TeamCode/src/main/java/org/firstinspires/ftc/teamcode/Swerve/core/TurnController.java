package org.firstinspires.ftc.teamcode.Swerve.core;

import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PidfGains;

/**
 * 轉向伺服的角度控制（每顆 pod 一個實例；不依賴 FTC SDK）
 *
 * 公式（e = 目標 − 目前，r = 目標自己的轉速，w = 輪子實際轉速）：
 *   u    = kP × e + kD × (r − w) + 轉速前饋(r)
 *   功率 = u + kF × sat(u / kSoftPower) + 卡住加力 × sat(u / kBoostSoftPower)
 *
 * 跟一般 PIDF 不同的地方：
 *   * kF 的方向跟著 u，不是跟著誤差：快到目標時 u 先變號，伺服會主動煞車，
 *     不用等衝過頭才反轉（舊版的衝過頭與來回擺就是這樣來的）
 *   * D 看的是輪子實際轉速，目標突然跳動時不會踢一下
 *   * r 是「邊走邊轉」時輪向目標自己的轉速，有前饋輪子才不會一直落後
 *
 * 死區遲滯：誤差 < 1° 停下來，之後要 > 2° 才重新動，避免雜訊讓伺服一直抽動
 * 卡住保護：推不動時慢慢加力；加到頂還是不動就休息一下再試（isStalled 給畫面顯示）
 *
 * ! 小參數全部鎖死在 1-1，要調的只有 PidfGains 的 P / D / F
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 控制計算
 *   3. 狀態查詢
 *   4. 工具方法
 */
public final class TurnController {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 鎖死的小參數（不調）
    private static final double kMaxDtSec = 0.1;             // 單位 s：超過就不相信這圈算出來的轉速
    private static final double kMinDtSec = 0.001;           // 單位 s：同一圈重複呼叫時，避免除出超大轉速
    private static final double kTargetJumpRad = Math.toRadians(15.0);   // 單位 rad：一圈跳超過這麼多 = 換目標，不是連續轉動
    private static final double kTargetRateFilterSec = 0.03; // 單位 s：目標轉速的低通時間（搖桿每 40 ms 才更新一次）
    private static final double kWheelRateFilterSec = 0.012; // 單位 s：輪子轉速的低通時間（編碼器雜訊，迴圈越快越明顯）
    private static final double kSoftPower = 0.03;           // 單位 power：u 在這個範圍內 kF 線性變號；太小會在目標附近來回擺
    // ! 卡住加力要用小得多的範圍：跟 kF 一樣的話，離目標 1° ~ 2° 時加力只剩一點點，會推不動又被當成卡住
    private static final double kBoostSoftPower = 0.01;      // 單位 power
    private static final double kHoldMaxRadPerSec = 1.2;     // 單位 rad/s：輪子和目標都比這慢，才算「停在目標上」
    private static final double kBoostMoveRad = Math.toRadians(1.5);     // 單位 rad：動超過這麼多就不用再加力
    private static final double kBoostDelaySec = 0.03;       // 單位 s：多久沒動才開始加力
    private static final double kBoostPowerPerSec = 1.0;     // 單位 power / s：加力速度
    private static final double kBoostMaxPower = 0.3;        // 單位 power：最多加多少
    private static final double kStallMoveRad = Math.toRadians(4.0);     // 單位 rad：動超過這麼多才算沒卡住（要大於編碼器雜訊）
    private static final double kStallGiveUpSec = 1.0;       // 單位 s：推這麼久都沒動 → 卡住，停止出力
    private static final double kStallRestSec = 0.25;        // 單位 s：每停這麼久就試推一次，推一樣久

    // 1-2 量出來的值（平常用 Constants 的；只有調參時會即時更換）
    private double servoFullSpeedPower = ModuleConstants.kServoFullSpeedPower;   // 單位 power

    // 1-3 狀態
    private boolean fresh = true;           // true = 剛 reset，沒有上一圈的資料
    private boolean holding = false;        // true = 在死區內休息
    private double lastTargetRad;           // 單位 rad
    private double lastCurrentRad;          // 單位 rad
    private double targetRateRadPerSec;     // 單位 rad/s：濾波後的目標轉速
    private double wheelRateRadPerSec;      // 單位 rad/s：濾波後的輪子轉速
    private double boostAnchorRad;          // 單位 rad：加力用，上一次「有在動」的位置
    private double boostSec;                // 單位 s：加力用，已經多久沒動
    private double stallAnchorRad;          // 單位 rad：卡住判斷用，上一次「有在動」的位置
    private double stallSec;                // 單位 s：卡住判斷用，已經推多久沒動（含休息時間）
    private boolean stalled = false;        // true = 卡住；真的動了或到位才解除

    // =====================================================================
    // 2. 控制計算
    // =====================================================================

    /** 清掉歷史資料：停車、換增益、換控制方式時呼叫 */
    public void reset() {
        fresh = true;
        holding = false;
        clearStall(lastCurrentRad);
    }

    /** 即時更換「全速功率」（調參用，意思見 Constants 1-3-3） */
    public void setServoFullSpeedPower(double power) {
        servoFullSpeedPower = power;
    }

    /**
     * 算伺服功率
     *
     * @param targetRad  目標輪向 (rad)
     * @param currentRad 目前輪向 (rad)
     * @param dtSec      距離上一次呼叫的時間 (s)
     * @param gains      P / D / F
     * @return 伺服功率，範圍 -1 ~ 1
     */
    public double calculate(double targetRad, double currentRad, double dtSec, PidfGains gains) {
        // ! NaN 會一直留在濾波器裡，那顆輪子就再也不會轉，所以一出現就停下並重新開始
        if (Double.isNaN(targetRad) || Double.isNaN(currentRad)) {
            reset();
            return 0.0;
        }

        double errorRad = SwerveMath.angleWrapRad(targetRad - currentRad);
        // ! 迴圈卡頓（超過 kMaxDtSec）：轉速重新算，dt 最多當成 kMaxDtSec
        // * 但「推了多久沒動」要繼續累積：每圈都很慢時，卡死的伺服才不會一直堵轉
        boolean late = !fresh && dtSec > kMaxDtSec;
        double dt = fresh ? kMinDtSec : SwerveMath.clamp(dtSec, kMinDtSec, kMaxDtSec);

        // 2-1 目標轉速 r 與輪子轉速 w
        // ! 目標一圈跳超過 kTargetJumpRad 是「換目標」，不能當成轉速，否則前饋會亂推
        if (fresh || late) {
            targetRateRadPerSec = 0.0;
            wheelRateRadPerSec = 0.0;
            if (fresh) clearStall(currentRad);
        } else {
            double targetStepRad = SwerveMath.angleWrapRad(targetRad - lastTargetRad);
            boolean jumped = Math.abs(targetStepRad) > kTargetJumpRad;
            // * 換目標：加力從頭算；正在休息的話馬上再試
            // ! 只有休息中才歸零：卡死時駕駛一直換方向，也要能累積到「卡住」而停下來
            if (jumped) {
                boostSec = 0.0;
                if (stallSec > kStallGiveUpSec) stallSec = 0.0;
            }
            double rate = jumped ? 0.0 : clampRate(targetStepRad / dt);
            targetRateRadPerSec += (rate - targetRateRadPerSec) * lowPass(dt, kTargetRateFilterSec);
            wheelRateRadPerSec += (clampRate(SwerveMath.angleWrapRad(currentRad - lastCurrentRad) / dt) - wheelRateRadPerSec)
                    * lowPass(dt, kWheelRateFilterSec);
        }
        lastTargetRad = targetRad;
        lastCurrentRad = currentRad;
        fresh = false;

        // 2-2 死區遲滯：進 kTurningDeadbandRad、出 kTurningLeaveRad
        // * 只是「高速經過」目標不能休息，要繼續煞車；目標自己還在轉時也不能休息，否則會一頓一頓
        holding = holding
                ? Math.abs(errorRad) < ModuleConstants.kTurningLeaveRad
                : Math.abs(errorRad) < ModuleConstants.kTurningDeadbandRad
                        && Math.abs(wheelRateRadPerSec) < kHoldMaxRadPerSec
                        && Math.abs(targetRateRadPerSec) < kHoldMaxRadPerSec;
        if (holding) {
            clearStall(currentRad);
            return 0.0;
        }

        // 2-3 PD + 目標轉速前饋（全速功率扣掉起動功率，剩下的跟轉速成正比）
        double u = gains.kP * errorRad
                + gains.kD * (targetRateRadPerSec - wheelRateRadPerSec)
                + (servoFullSpeedPower - gains.kF)
                        * targetRateRadPerSec / ModuleConstants.kServoMaxRadPerSec;

        // 2-4 卡住：先慢慢加力，還是不動就休息一下再試，避免伺服一直堵轉發熱
        if (Math.abs(SwerveMath.angleWrapRad(currentRad - stallAnchorRad)) > kStallMoveRad) clearStall(currentRad);
        if (Math.abs(SwerveMath.angleWrapRad(currentRad - boostAnchorRad)) > kBoostMoveRad) {
            boostAnchorRad = currentRad;
            boostSec = 0.0;
        }
        boostSec = late ? 0.0 : boostSec + dt;   // * 卡頓後先正常推，不要一回來就加力
        stallSec += dt;
        if (stallSec > kStallGiveUpSec) {
            stalled = true;
            boostSec = 0.0;
            // * 退回 kStallRestSec 就好，不從 0 開始：試推 0.25 s、休息 0.25 s，輪子鬆開後很快就能恢復
            if (stallSec > kStallGiveUpSec + kStallRestSec) stallSec = kStallGiveUpSec - kStallRestSec;
            return 0.0;
        }
        double boost = SwerveMath.clamp((boostSec - kBoostDelaySec) * kBoostPowerPerSec, 0.0, kBoostMaxPower);

        // 2-5 起動功率的方向跟著 u：u 變號 = 主動煞車
        return SwerveMath.clamp(u + gains.kF * SwerveMath.clamp(u / kSoftPower, -1.0, 1.0)
                + boost * SwerveMath.clamp(u / kBoostSoftPower, -1.0, 1.0), -1.0, 1.0);
    }

    // =====================================================================
    // 3. 狀態查詢
    // =====================================================================

    /** true = 推很久都不動；輪子真的動了或到位才會解除（檢查齒輪、線、伺服） */
    public boolean isStalled() {
        return stalled;
    }

    // =====================================================================
    // 4. 工具方法
    // =====================================================================

    /** 輪子有在動（或到位、重新開始）：加力與卡住判斷都從現在的位置重新算 */
    private void clearStall(double currentRad) {
        boostAnchorRad = stallAnchorRad = currentRad;
        boostSec = stallSec = 0.0;
        stalled = false;
    }

    /** 轉速限制在伺服做得到的範圍 (rad/s) */
    private static double clampRate(double rateRadPerSec) {
        return SwerveMath.clamp(rateRadPerSec,
                -ModuleConstants.kServoMaxRadPerSec, ModuleConstants.kServoMaxRadPerSec);
    }

    /** 一階低通這一圈要跟上的比例 (0 ~ 1)：用時間算，迴圈快慢不影響濾波效果 */
    private static double lowPass(double dtSec, double filterSec) {
        return 1.0 - Math.exp(-dtSec / filterSec);
    }
}
