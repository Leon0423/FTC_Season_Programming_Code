package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;

/**
 * 自寫 Auto 的所有調參值（可變物件）
 *
 *   - 控制器每圈都直接讀這裡的欄位，改欄位就能即時生效；
 *     執行中改這些欄位的有：DesktopSim 網頁、實車的 tuning/AutoLiveTuner（HTTP，只在主迴圈改）；
 *   - defaults() 從 Constants.AutoConstants 複製一份，不會改到 Constants。
 *
 * 單位規則：名稱帶單位；角度一律 rad（Constants 裡已經是 rad，這裡不再換算）。
 *
 * 檔案分區：
 *   1. 欄位：平移
 *   2. 欄位：朝向
 *   3. 欄位：曲線
 *   4. 欄位：到點判定 / 停止輸出死區
 *   5. 建構子 / 預設值
 *   6. 工具方法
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
    public double maxOmegaRadPerSec;          // 單位 rad/s：朝向 profile 最大角速度
    public double maxAlphaRadPerSec2;         // 單位 rad/s²：朝向 profile 最大角加速度
    public double kFThetaRadPerSec;           // 單位 rad/s：F 項，omega += kF × sign(誤差)，推過靜摩擦

    // =====================================================================
    // 3. 欄位：曲線
    // =====================================================================

    public double kPCrossTrack;               // 單位 (m/s) / m：偏離曲線時拉回來的力道
    public double maxLateralAccelMps2;        // 單位 m/s²：彎道降速
    public double curveHandoffMeters;         // 單位 m：剩多少距離交給 DriveToPose
    public double closestSearchWindowMeters;  // 單位 m：findClosest 往前找的範圍
    public int curveSampleCount;              // 曲線取樣點數（建立 BezierCurve 時才讀）

    // =====================================================================
    // 4. 欄位：到點判定 / 停止輸出死區
    // =====================================================================

    // 4-1 到點（settle）容許：誤差在這之內連續 settleTimeSec 才算到點
    public double positionToleranceMeters;    // 單位 m
    public double headingToleranceRad;        // 單位 rad
    public double settleTimeSec;              // 單位 s：連續在容許範圍內多久才算到點
    public double pathEndTimeoutSec;          // 單位 s：到尾端後最多再等多久，沒停穩也算到點（Pedro 尾端逾時）
    // 4-2 停止輸出死區：誤差小於此值才把輸出歸 0
    // ! 死區一定要小於上面的容許值，不然車子會停在容許範圍外、永遠不算到點
    public double positionDeadbandMeters;     // 單位 m
    public double headingDeadbandRad;         // 單位 rad

    // =====================================================================
    // 5. 建構子 / 預設值
    // =====================================================================

    /** 全部為 0；一般請用 defaults() */
    public AutoGains() {
    }

    /** 從 Constants.AutoConstants 複製每一個值 */
    public static AutoGains defaults() {
        AutoGains g = new AutoGains();
        // 5-1 平移
        g.kPTranslation = AutoConstants.kPTranslation;
        g.maxAccelMps2 = AutoConstants.kMaxAccelerationMetersPerSecondSquared;
        g.maxDecelMps2 = AutoConstants.kMaxDecelMetersPerSecondSquared;
        // 5-2 朝向
        g.kPTheta = AutoConstants.kPThetaController;
        g.maxOmegaRadPerSec = AutoConstants.kThetaControllerConstraints.maxVelocity;
        g.maxAlphaRadPerSec2 = AutoConstants.kThetaControllerConstraints.maxAcceleration;
        g.kFThetaRadPerSec = AutoConstants.kFThetaRadPerSec;
        // 5-3 曲線
        g.kPCrossTrack = AutoConstants.kPCrossTrack;
        g.maxLateralAccelMps2 = AutoConstants.kMaxLateralAccelMps2;
        g.curveHandoffMeters = AutoConstants.kCurveHandoffMeters;
        g.closestSearchWindowMeters = AutoConstants.kClosestSearchWindowMeters;
        g.curveSampleCount = AutoConstants.kCurveSampleCount;
        // 5-4 到點判定
        g.positionToleranceMeters = AutoConstants.kPositionToleranceMeters;
        g.headingToleranceRad = AutoConstants.kHeadingToleranceRad;
        g.settleTimeSec = AutoConstants.kSettleTimeSec;
        g.pathEndTimeoutSec = AutoConstants.kPathEndTimeoutSec;
        g.positionDeadbandMeters = AutoConstants.kPositionDeadbandMeters;
        g.headingDeadbandRad = AutoConstants.kHeadingDeadbandRad;
        return g;
    }

    // =====================================================================
    // 6. 工具方法
    // =====================================================================

    /** 複製一份（之後改其中一份不會影響另一份） */
    public AutoGains copy() {
        AutoGains g = new AutoGains();
        g.kPTranslation = kPTranslation;
        g.maxAccelMps2 = maxAccelMps2;
        g.maxDecelMps2 = maxDecelMps2;
        g.kPTheta = kPTheta;
        g.maxOmegaRadPerSec = maxOmegaRadPerSec;
        g.maxAlphaRadPerSec2 = maxAlphaRadPerSec2;
        g.kFThetaRadPerSec = kFThetaRadPerSec;
        g.kPCrossTrack = kPCrossTrack;
        g.maxLateralAccelMps2 = maxLateralAccelMps2;
        g.curveHandoffMeters = curveHandoffMeters;
        g.closestSearchWindowMeters = closestSearchWindowMeters;
        g.curveSampleCount = curveSampleCount;
        g.positionToleranceMeters = positionToleranceMeters;
        g.headingToleranceRad = headingToleranceRad;
        g.settleTimeSec = settleTimeSec;
        g.pathEndTimeoutSec = pathEndTimeoutSec;
        g.positionDeadbandMeters = positionDeadbandMeters;
        g.headingDeadbandRad = headingDeadbandRad;
        return g;
    }
}
