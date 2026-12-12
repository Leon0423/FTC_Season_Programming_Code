package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;

/**
 * 自寫 Auto 共用的小工具（純計算）
 *
 *   - 不用 SwerveModule.angleWrap()：SwerveModule 會 import 硬體類別，
 *   - DesktopSim 用純 javac 編譯時不想把硬體類別一起拉進來。
 *
 * 檔案分區：
 *   1. 建構子（不可建立實例）
 *   2. 角度工具
 *   3. 數值工具
 */
public final class AutoMath {

    // =====================================================================
    // 1. 建構子（不可建立實例）
    // =====================================================================

    private AutoMath() {
    }

    // =====================================================================
    // 2. 角度工具
    // =====================================================================

    /** 把角度包到 (−π, π]，單位 rad */
    public static double angleWrapRad(double angleRad) {
        double wrappedRad = angleRad % (2.0 * Math.PI);
        if (wrappedRad > Math.PI) {
            wrappedRad -= 2.0 * Math.PI;
        } else if (wrappedRad <= -Math.PI) {
            wrappedRad += 2.0 * Math.PI;
        }
        return wrappedRad;
    }

    // =====================================================================
    // 3. 數值工具
    // =====================================================================

    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    /**
     * 控制迴圈的 dt 限制在 [0, kMaxControlDtSec]
     * 注意：NaN / 負值當成 0，避免 profile 或 settle 計時倒退
     */
    public static double clampDtSec(double dtSec) {
        if (!(dtSec > 0.0)) {
            return 0.0;
        }
        return Math.min(dtSec, AutoConstants.kMaxControlDtSec);
    }
}
