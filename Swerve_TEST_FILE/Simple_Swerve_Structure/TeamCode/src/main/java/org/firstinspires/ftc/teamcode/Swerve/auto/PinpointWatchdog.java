package org.firstinspires.ftc.teamcode.Swerve.auto;

/**
 * Pinpoint 健康檢查（計畫規則 C）
 *
 *   連續 faultSamples 圈都不是 READY 才判定掉線；判定後鎖住（latched），
 *   之後就算恢復 READY 也維持 faulted，直到 reset()。
 *   - 跟轉向編碼器的 kEncoderFaultSamples 同樣作法，避免單一圈 I2C 異常就結束整場 Auto
 *   注意：未達 N 圈之前這圈照常輸出（位置是上一圈的值），由呼叫端決定
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 更新 / 讀取
 */
public final class PinpointWatchdog {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private final int faultSamples;   // 連續幾圈不是 READY 才判定掉線
    private int badCount = 0;         // 目前連續不是 READY 的圈數
    private boolean faulted = false;  // 已判定掉線（鎖住）

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /** @param faultSamples 連續幾圈不是 READY 才判定掉線（小於 1 時當成 1） */
    public PinpointWatchdog(int faultSamples) {
        this.faultSamples = Math.max(1, faultSamples);
    }

    // =====================================================================
    // 3. 更新 / 讀取
    // =====================================================================

    /**
     * 每圈呼叫一次
     *
     * @param readyThisLoop 這圈 swerve.isPinpointReady()
     * @return true = 已判定掉線（鎖住）
     */
    public boolean update(boolean readyThisLoop) {
        if (faulted) {
            return true;
        }
        if (readyThisLoop) {
            badCount = 0;
        } else {
            badCount++;
            if (badCount >= faultSamples) {
                faulted = true;
            }
        }
        return faulted;
    }

    public boolean isFaulted() {
        return faulted;
    }

    public int getBadCount() {
        return badCount;
    }

    /** 清除計數與鎖住狀態（例如重新開始一場 Auto） */
    public void reset() {
        badCount = 0;
        faulted = false;
    }
}
