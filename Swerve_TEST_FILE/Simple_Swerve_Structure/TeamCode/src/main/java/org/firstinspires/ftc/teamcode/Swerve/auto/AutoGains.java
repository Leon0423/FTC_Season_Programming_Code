package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;

/**
 * 自寫 Auto 的調參值（可變物件，只放「給人調」的值）
 *
 *   - 控制器每圈都直接讀這裡的欄位，改欄位就能即時生效；
 *     執行中改這些欄位的有：DesktopSim 網頁、實車的 tuning/AutoLiveTuner（HTTP，只在主迴圈改）。
 *   - 容許值、死區、逾時、朝向 profile 上限、曲線取樣等小參數鎖死在 Constants.AutoConstants，
 *     控制器直接讀常數，不放在這裡。
 *   - defaults() 從 Constants.AutoConstants 複製一份，不會改到 Constants。
 *
 * 檔案分區：
 *   1. 欄位：平移
 *   2. 欄位：朝向
 *   3. 欄位：曲線
 *   4. 預設值
 */
public final class AutoGains {

    // =====================================================================
    // 1. 欄位：平移
    // =====================================================================

    public double kPTranslation;              // 單位 (m/s) / m：最後幾公分的收斂
    public double maxAccelMps2;               // 單位 m/s²：加速上限（只限制往上）
    public double maxDecelMps2;               // 單位 m/s²：減速曲線 √(2 × a × d)

    // =====================================================================
    // 2. 欄位：朝向
    // =====================================================================

    public double kPTheta;                    // 單位 (rad/s) / rad
    public double kFThetaRadPerSec;           // 單位 rad/s：F 項，omega += kF × sign(誤差)，推過靜摩擦

    // =====================================================================
    // 3. 欄位：曲線
    // =====================================================================

    public double kPCrossTrack;               // 單位 (m/s) / m：偏離曲線時拉回來的力道
    public double maxLateralAccelMps2;        // 單位 m/s²：彎道降速

    // =====================================================================
    // 4. 預設值
    // =====================================================================

    private AutoGains() {
    }

    /** 從 Constants.AutoConstants 複製每一個值 */
    public static AutoGains defaults() {
        AutoGains g = new AutoGains();
        g.kPTranslation = AutoConstants.kPTranslation;
        g.maxAccelMps2 = AutoConstants.kMaxAccelerationMetersPerSecondSquared;
        g.maxDecelMps2 = AutoConstants.kMaxDecelMetersPerSecondSquared;
        g.kPTheta = AutoConstants.kPThetaController;
        g.kFThetaRadPerSec = AutoConstants.kFThetaRadPerSec;
        g.kPCrossTrack = AutoConstants.kPCrossTrack;
        g.maxLateralAccelMps2 = AutoConstants.kMaxLateralAccelMps2;
        return g;
    }
}
