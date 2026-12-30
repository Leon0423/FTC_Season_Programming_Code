package org.firstinspires.ftc.teamcode.Swerve.core;

import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PidfGains;

/**
 * 轉向伺服的角度控制
 * ! 小參數全部鎖死在 1-1，要調的只有 PidfGains 的 P / D / F；半速功率是量出來的（Constants 2-6）
 */
public final class TurnController {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 鎖死的小參數（不調）
    private static final double kMaxDtSec = 0.1;             // 超過就不相信這圈算出來的轉速
    private static final double kMinDtSec = 0.001;           // 同一圈重複呼叫時
    private static final double kTargetJumpRad = Math.toRadians(15.0);   // 一圈跳超過這麼多 = 換目標
    private static final double kTargetRateFilterSec = 0.03;
    private static final double kWheelRateFilterSec = 0.012;
    private static final double kHalfSpeedRadPerSec = Math.toRadians(250.0);   // 半速功率是在這個轉速量的
    // ! 太大（之前 0.03）輪子會提早停在離目標約 7° 的地方，最後幾度多花約 0.2 s；太小會在目標附近來回擺
    private static final double kSoftPower = 0.015;          // 單位 power：u 在這個範圍內 kF 線性變號
    // ! 卡住加力要用小得多的範圍：跟 kF 一樣的話，離目標 1° ~ 2° 時加力只剩一點點，會推不動又被當成卡住
    private static final double kBoostSoftPower = 0.01;
    private static final double kHoldMaxRadPerSec = 1.2;     // 輪子和目標都比這慢
    private static final double kBoostMoveRad = Math.toRadians(1.5);     // 動超過這麼多就不用再加力
    private static final double kBoostDelaySec = 0.03;       // 多久沒動才開始加力
    private static final double kBoostPowerPerSec = 1.0;     // 加力速度
    private static final double kBoostMaxPower = 0.3;        // 最多加多少
    private static final double kStallMoveRad = Math.toRadians(4.0);
    private static final double kStallGiveUpSec = 1.0;       // 推這麼久都沒動 → 卡住
    private static final double kStallRestSec = 0.25;        // 每停這麼久就試推一次

    // 1-2 狀態
    private boolean fresh = true;           // true = 剛 reset
    private boolean holding = false;        // true = 在死區內休息
    private double lastTargetRad;
    private double lastCurrentRad;
    private double targetRateRadPerSec;     // 濾波後的目標轉速
    private double wheelRateRadPerSec;      // 濾波後的輪子轉速
    private double boostAnchorRad;          // 加力用
    private double boostSec;                // 加力用
    private double stallAnchorRad;          // 卡住判斷用
    private double stallSec;                // 卡住判斷用
    private boolean stalled = false;        // true = 卡住

    // =====================================================================
    // 2. 控制計算
    // =====================================================================

    /** 清掉歷史資料：停車、換增益、換控制方式時呼叫 */
    public void reset() {
        fresh = true;
        holding = false;
        clearStall(lastCurrentRad);
    }

    /** 算伺服功率；smallDeadband：true = 用自動行駛中的小死區 */
    public double calculate(double targetRad, double currentRad, double dtSec, PidfGains gains, double halfSpeedPower,
                            boolean smallDeadband) {
        // ! NaN 會一直留在濾波器裡，那顆輪子就再也不會轉，所以一出現就停下並重新開始
        if (Double.isNaN(targetRad) || Double.isNaN(currentRad)) {
            reset();
            return 0.0;
        }

        double errorRad = SwerveMath.angleWrapRad(targetRad - currentRad);
        // ! 迴圈卡頓（超過 kMaxDtSec）：轉速重新算，dt 最多當成 kMaxDtSec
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

        // 2-2 死區遲滯：小於 enterRad 停下來，超過 leaveRad 才重新動
        double enterRad = smallDeadband ? ModuleConstants.kDrivingTurnDeadbandRad : ModuleConstants.kTurningDeadbandRad;
        double leaveRad = smallDeadband ? ModuleConstants.kDrivingTurnLeaveRad : ModuleConstants.kTurningLeaveRad;
        holding = holding
                ? Math.abs(errorRad) < leaveRad
                : Math.abs(errorRad) < enterRad
                        && Math.abs(wheelRateRadPerSec) < kHoldMaxRadPerSec
                        && Math.abs(targetRateRadPerSec) < kHoldMaxRadPerSec;
        if (holding) {
            clearStall(currentRad);
            return 0.0;
        }

        // 2-3 PD + 目標轉速前饋：半速功率扣掉 F，剩下的跟轉速成正比
        // ! 半速功率比 F 小就不加：變成負的會倒著推
        double u = gains.kP * errorRad
                + gains.kD * (targetRateRadPerSec - wheelRateRadPerSec)
                + Math.max(0.0, halfSpeedPower - gains.kF) * targetRateRadPerSec / kHalfSpeedRadPerSec;

        // 2-4 卡住：先慢慢加力，還是不動就休息一下再試，避免伺服一直堵轉發熱
        if (Math.abs(SwerveMath.angleWrapRad(currentRad - stallAnchorRad)) > kStallMoveRad) clearStall(currentRad);
        if (Math.abs(SwerveMath.angleWrapRad(currentRad - boostAnchorRad)) > kBoostMoveRad) {
            boostAnchorRad = currentRad;
            boostSec = 0.0;
        }
        boostSec = late ? 0.0 : boostSec + dt;
        stallSec += dt;
        if (stallSec > kStallGiveUpSec) {
            stalled = true;
            boostSec = 0.0;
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

    /** true = 推很久都不動 */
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
