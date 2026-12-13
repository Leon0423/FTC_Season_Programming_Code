package org.firstinspires.ftc.teamcode.Swerve;

import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;

import java.util.Locale;

/**
 * TeleOp heading hold 的調參值（可在執行中修改）
 *
 *   TeleOp：SwerveJoystickCmd 預設用 defaults()，也就是 OIConstants 5-5 的值，行為跟改版前相同。
 *   調參：PidfLiveTuner 的 heading 測試會改這份物件，下一圈就生效。
 *
 * 單位（內部一律 rad）：
 *   kP                 (rad/s) / rad
 *   maxOmegaRadPerSec  rad/s
 *   toleranceRad       rad（誤差小於此值不修正）
 *   delaySec           s（放開旋轉搖桿、限制器歸零後再等多久才鎖）
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構 / 預設值
 *   3. 工具方法
 */
public final class HeadingHoldGains {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    public double kP;                  // 單位 (rad/s) / rad
    public double maxOmegaRadPerSec;   // 單位 rad/s
    public double toleranceRad;        // 單位 rad
    public double delaySec;            // 單位 s

    // =====================================================================
    // 2. 建構 / 預設值
    // =====================================================================

    public HeadingHoldGains(double kP, double maxOmegaRadPerSec, double toleranceRad, double delaySec) {
        this.kP = kP;
        this.maxOmegaRadPerSec = maxOmegaRadPerSec;
        this.toleranceRad = toleranceRad;
        this.delaySec = delaySec;
    }

    /** OIConstants 5-5 的值（容許誤差 deg → rad 只在這裡換算一次） */
    public static HeadingHoldGains defaults() {
        return new HeadingHoldGains(
                OIConstants.kHeadingHoldP,
                OIConstants.kHeadingHoldMaxAngularSpeedRadiansPerSecond,
                Math.toRadians(OIConstants.kHeadingHoldToleranceDeg),
                OIConstants.kHeadingHoldDelaySec);
    }

    // =====================================================================
    // 3. 工具方法
    // =====================================================================

    public HeadingHoldGains copy() {
        return new HeadingHoldGains(kP, maxOmegaRadPerSec, toleranceRad, delaySec);
    }

    /** JSON 片段（角度以 deg 給人看） */
    public String toJson() {
        return String.format(Locale.US,
                "{\"kP\":%.4f,\"maxOmegaDegPerSec\":%.2f,\"toleranceDeg\":%.3f,\"delaySec\":%.3f}",
                kP, Math.toDegrees(maxOmegaRadPerSec), Math.toDegrees(toleranceRad), delaySec);
    }
}
