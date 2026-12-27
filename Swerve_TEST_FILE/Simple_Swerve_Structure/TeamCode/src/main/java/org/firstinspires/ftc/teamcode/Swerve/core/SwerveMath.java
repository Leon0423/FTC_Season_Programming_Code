package org.firstinspires.ftc.teamcode.Swerve.core;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;

/**
 * Swerve 共用的小工具（純計算，不碰硬體）
 *
 * 檔案分區：
 *   1. 角度
 *   2. 數值
 *   3. 停車速度
 *   4. 內部類別 Pose2d：位置 + 朝向
 */
public final class SwerveMath {

    private SwerveMath() {
    }

    // =====================================================================
    // 1. 角度
    // =====================================================================

    /** 把角度包到 -π ~ π (rad)：兩個角度相減後一定要包，否則 350° 會被當成要轉一大圈 */
    public static double angleWrapRad(double angleRad) {
        double wrappedRad = angleRad % (2.0 * Math.PI);
        if (wrappedRad > Math.PI) return wrappedRad - 2.0 * Math.PI;
        if (wrappedRad < -Math.PI) return wrappedRad + 2.0 * Math.PI;
        return wrappedRad;
    }

    // =====================================================================
    // 2. 數值
    // =====================================================================

    /** 限制在 min ~ max 之間 */
    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    /**
     * 一圈的時間限制在 0 ~ kMaxControlDtSec (s)：卡頓一下時，速度才不會一口氣跳太多
     * ! NaN、負值都當成 0
     */
    public static double clampDtSec(double dtSec) {
        return dtSec > 0.0 ? Math.min(dtSec, AutoConstants.kMaxControlDtSec) : 0.0;
    }

    // =====================================================================
    // 3. 停車速度
    // =====================================================================

    /**
     * 離目標還有 distance 時，最快可以多快（平移用 m、旋轉用 rad，公式一樣）
     *   遠處：√(2 × 減速度 × 距離)，用固定的力道煞車
     *   近處：kP × 距離，越近越慢，平順停下
     *   * 兩段接起來的地方速度與斜率都相同，所以整段煞車都不會超過 decel
     *
     * @param distance 還差多少，必須 ≥ 0
     * @param kP       近處的比例（1/s）
     * @param decel    減速度上限
     */
    public static double approachSpeed(double distance, double kP, double decel) {
        double linearDistance = decel / (kP * kP);
        return distance <= linearDistance
                ? kP * distance
                : Math.sqrt(2.0 * decel * (distance - linearDistance / 2.0));
    }

    // =====================================================================
    // 4. 內部類別 Pose2d
    // =====================================================================

    /** 場地上的位置 (m) 與朝向 (rad，逆時針為正)；建立後不能改 */
    public static final class Pose2d {
        private final double xMeters, yMeters, headingRad;

        public Pose2d(double xMeters, double yMeters, double headingRad) {
            this.xMeters = xMeters;
            this.yMeters = yMeters;
            this.headingRad = headingRad;
        }

        public double getX() {
            return xMeters;
        }

        public double getY() {
            return yMeters;
        }

        public double getHeading() {
            return headingRad;
        }
    }
}
