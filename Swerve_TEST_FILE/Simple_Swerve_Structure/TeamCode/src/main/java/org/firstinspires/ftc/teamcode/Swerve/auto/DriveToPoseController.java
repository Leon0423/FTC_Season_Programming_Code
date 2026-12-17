package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;

/**
 * 點對點控制器（計畫 1-1）：給終點 Pose2d + 速度上限，輸出場地座標速度
 *
 *   純計算類別：不碰硬體、不讀時鐘，時間都從 dt 進來（DesktopSim 可以直接測）。
 *
 *   平移（向量算，不分 x / y 各自 P）：
 *     目標速度 = min(kPTranslation × d, √(2 × maxDecel × d), maxSpeed)
 *     目標速度 = min(目標速度, 上次速度 + maxAccel × dt)   ← 只限制往上，減速交給 √(2ad)
 *     方向     = (dx, dy) / d
 *     d < 位置死區（positionDeadbandMeters）→ 平移輸出 0、上次速度歸 0
 *   朝向：HeadingController（共用規則 A）
 *   到點：在容許範圍（positionToleranceMeters / headingToleranceRad）內就 settleSec += dt，
 *         否則歸 0；settleSec ≥ settleTimeSec 才算到點
 *   尾端逾時（仿照 Pedro pathEndTimeoutConstraint）：位置進入容許範圍且朝向 profile 走完後開始計時，
 *         不歸 0；超過 pathEndTimeoutSec 沒停穩也算到點（避免在尾端來回晃、永遠不換段）
 *     - 死區 < 容許：進入容許範圍後輸出不會立刻歸 0，車子繼續收斂到死區內，不會停在容許邊緣
 *     - 不用 SolversLib Debouncer（L4：它的單位其實是毫秒）
 *   段逾時（被擋住保護）：第一圈依距離 / 角度 / 速度上限估計時間，從第一圈就開始計時，
 *         超過 estimateTimeoutSec() 就算到點（不需要先進入容許範圍）
 *     - 曲線交接（keepHeadingController = true）時關閉：曲線段的逾時由 CurveFollower 整段計算
 *
 * 單位：位置 m、角度 rad、速度 m/s、時間 s。
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 設定目標
 *   4. 每圈計算
 *   5. 到點判定 / 讀取狀態
 *   6. 共用速度公式（CurveFollower 也用）
 *   7. 段逾時估計（CurveFollower 也用）
 */
public final class DriveToPoseController {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 調參值與朝向控制器
    private final AutoGains gains;
    private final HeadingController headingController;

    // 1-2 目標
    private Pose2d target = null;               // 單位 m, rad
    private double maxSpeedMps = 0.0;           // 這段的速度上限，單位 m/s
    private boolean headingStartPending = false; // 下一圈用量到的朝向 start 朝向控制器

    // 1-3 狀態
    private double lastSpeedMps = 0.0;          // 上一圈輸出的平移速度，單位 m/s（換目標時沿用）
    private double settleSec = 0.0;             // 連續在容許範圍內的時間，單位 s
    private boolean reachedEnd = false;         // 已經「到尾端」（尾端逾時開始計時，之後不歸 0）
    private double endSec = 0.0;                // 到尾端後經過的時間，單位 s
    private double distanceErrorMeters = 0.0;
    private double headingErrorRad = 0.0;

    // 1-4 段逾時（被擋住保護）
    private boolean segmentTimeoutEnabled = true;  // 曲線交接時關閉（由 CurveFollower 整段計算）
    private boolean segmentTimeoutPending = false; // 下一圈用量到的位置估計逾時時間
    private double segmentTimeoutSec = Double.POSITIVE_INFINITY; // 單位 s
    private double segmentSec = 0.0;               // 這段已經跑了多久，單位 s

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public DriveToPoseController(AutoGains gains) {
        if (gains == null) {
            throw new IllegalArgumentException("gains 不可為 null");
        }
        this.gains = gains;
        this.headingController = new HeadingController(gains);
    }

    // =====================================================================
    // 3. 設定目標
    // =====================================================================

    /**
     * @param targetMetersRad       終點（位置 m、車頭角度 rad）
     * @param maxSpeedMps           這段的速度上限，單位 m/s
     * @param keepHeadingController true = 不 reset 朝向控制器（曲線交接用，角速度連續）；
     *                              false = 下一圈用量到的朝向重新 start
     *   - keep = true（曲線交接）：上次速度沿用，速度才連續；keep = false（新的一段）：上次速度歸 0
     *   - 段逾時：keep = false 時下一圈估計並開始計時；keep = true（曲線交接）時關閉
     */
    public void setTarget(Pose2d targetMetersRad, double maxSpeedMps, boolean keepHeadingController) {
        if (targetMetersRad == null) {
            throw new IllegalArgumentException("target 不可為 null");
        }
        if (!(maxSpeedMps >= 0.0) || Double.isInfinite(maxSpeedMps)) {
            throw new IllegalArgumentException("maxSpeedMps 必須是 ≥ 0 的有限數字：" + maxSpeedMps);
        }
        this.target = targetMetersRad;
        this.maxSpeedMps = maxSpeedMps;
        if (keepHeadingController && headingController.isStarted()) {
            headingController.retarget(targetMetersRad.getHeading());
            headingStartPending = false;
        } else {
            headingStartPending = true;
            // ! 新的一段一定從靜止開始：上一段若是逾時結束，留下的速度不能帶進來
            lastSpeedMps = 0.0;
        }
        settleSec = 0.0;
        reachedEnd = false;
        endSec = 0.0;
        segmentTimeoutEnabled = !keepHeadingController;
        segmentTimeoutPending = segmentTimeoutEnabled;
        segmentTimeoutSec = Double.POSITIVE_INFINITY;
        segmentSec = 0.0;
    }

    // =====================================================================
    // 4. 每圈計算
    // =====================================================================

    /**
     * @param currentPose 目前位置（m, rad）
     * @param dtSec       距離上一圈的時間，單位 s（限制在 [0, kMaxControlDtSec]）
     * @return 場地座標速度
     */
    public FieldSpeeds calculate(Pose2d currentPose, double dtSec) {
        if (target == null || currentPose == null) {
            return FieldSpeeds.zero();
        }
        // 4-1 dt 限制
        double dtClampedSec = AutoMath.clampDtSec(dtSec);
        double headingRad = currentPose.getHeading();

        // 4-2 朝向控制器：換段後第一圈用量到的朝向開始
        if (headingStartPending) {
            headingController.start(headingRad, target.getHeading());
            headingStartPending = false;
        }

        // 4-3 平移誤差
        double dxMeters = target.getX() - currentPose.getX();
        double dyMeters = target.getY() - currentPose.getY();
        distanceErrorMeters = Math.hypot(dxMeters, dyMeters);

        // 4-3-1 段逾時：第一圈用量到的距離 / 角度估計，之後每圈累加
        // ! 用 clamp 後的 dt 累加：loop 比 kMaxControlDtSec 慢時計時也會變慢（逾時只會延後，不會提早）
        if (segmentTimeoutPending) {
            double headingDeltaRad = AutoMath.angleWrapRad(target.getHeading() - headingRad);
            segmentTimeoutSec = estimateTimeoutSec(distanceErrorMeters, headingDeltaRad, maxSpeedMps, gains);
            segmentTimeoutPending = false;
        }
        if (segmentTimeoutEnabled) {
            segmentSec += dtClampedSec;
        }

        // 4-4 平移速度
        double vxMps = 0.0;
        double vyMps = 0.0;
        if (distanceErrorMeters < AutoConstants.kPositionDeadbandMeters) {
            // ! 死區內直接輸出 0，避免 kS 在目標附近來回推（死區比到點容許小，見 4-6）
            lastSpeedMps = 0.0;
        } else {
            double speedMps = approachSpeedMps(distanceErrorMeters, lastSpeedMps, maxSpeedMps, dtClampedSec, gains);
            lastSpeedMps = speedMps;
            vxMps = speedMps * dxMeters / distanceErrorMeters;
            vyMps = speedMps * dyMeters / distanceErrorMeters;
        }

        // 4-5 朝向（死區內且 profile 走完時 HeadingController 自己輸出 0）
        double omegaRadPerSec = headingController.calculate(headingRad, dtClampedSec);
        headingErrorRad = headingController.getErrorRad();

        // 4-6 到點判定：dt 累加的 settle 計時（用容許值，不是死區）
        if (distanceErrorMeters < AutoConstants.kPositionToleranceMeters
                && Math.abs(headingErrorRad) < AutoConstants.kHeadingToleranceRad) {
            settleSec += dtClampedSec;
        } else {
            settleSec = 0.0;
        }

        // 4-7 尾端逾時（仿照 Pedro pathEndTimeoutConstraint）
        // * 到尾端 = 位置在容許內 + 朝向 profile 走完；原地轉的段要先轉完才開始計時
        // * 開始後不歸 0：在容許邊緣來回晃、或車頭差一點轉不過去，時間到也會換段
        if (!reachedEnd
                && distanceErrorMeters < AutoConstants.kPositionToleranceMeters
                && headingController.isProfileDone()) {
            reachedEnd = true;
        }
        if (reachedEnd) {
            endSec += dtClampedSec;
        }

        return new FieldSpeeds(vxMps, vyMps, omegaRadPerSec);
    }

    // =====================================================================
    // 5. 到點判定 / 讀取狀態
    // =====================================================================

    /** 換段條件：在容許範圍內連續停滿 settleTimeSec，或尾端逾時，或段逾時 */
    public boolean atTarget() {
        return target != null && (settleSec >= AutoConstants.kSettleTimeSec || isEndTimedOut() || isSegmentTimedOut());
    }

    /**
     * true = 段逾時：從這段第一圈算起超過 getSegmentTimeoutSec()（多半是被擋住）
     * ! 曲線交接後的 DriveToPose 一律為 false，曲線段要看 CurveFollower.isSegmentTimedOut()
     */
    public boolean isSegmentTimedOut() {
        return segmentTimeoutEnabled && segmentSec >= segmentTimeoutSec;
    }

    /** 這段已經跑了多久，單位 s（曲線交接後為 0） */
    public double getSegmentSec() {
        return segmentSec;
    }

    /** 這段的逾時時間，單位 s（還沒估計或關閉時為無限大） */
    public double getSegmentTimeoutSec() {
        return segmentTimeoutSec;
    }

    /**
     * true = 尾端逾時：到尾端後 pathEndTimeoutSec 內沒停穩（telemetry 用來分辨「停穩」還是「逾時」）
     * ! 已經停穩時也可能同時為 true，判斷時先看 isSettled()
     */
    public boolean isEndTimedOut() {
        return reachedEnd && endSec >= AutoConstants.kPathEndTimeoutSec;
    }

    /** true = 在容許範圍內連續停滿 settleTimeSec */
    public boolean isSettled() {
        return target != null && settleSec >= AutoConstants.kSettleTimeSec;
    }

    /** 到尾端後經過的時間，單位 s（還沒到尾端時為 0） */
    public double getEndSec() {
        return endSec;
    }

    /** 到終點的直線距離，單位 m */
    public double getDistanceErrorMeters() {
        return distanceErrorMeters;
    }

    /** 朝向誤差（目標 − 連續朝向），單位 rad */
    public double getHeadingErrorRad() {
        return headingErrorRad;
    }

    public double getLastSpeedMps() {
        return lastSpeedMps;
    }

    /** 曲線交接時把曲線的上次速度帶進來（速度連續，L9） */
    public void setLastSpeedMps(double speedMps) {
        lastSpeedMps = (speedMps > 0.0 && !Double.isInfinite(speedMps)) ? speedMps : 0.0;
    }

    public HeadingController getHeadingController() {
        return headingController;
    }

    public double getSettleSec() {
        return settleSec;
    }

    // =====================================================================
    // 6. 共用速度公式（CurveFollower 也用）
    // =====================================================================

    /**
     * 靠近目標的速度（DriveToPose 與 CurveFollower 共用，交接時速度連續）
     *
     * @param distanceMeters 剩餘距離，單位 m
     * @param lastSpeedMps   上一圈的速度，單位 m/s
     * @param maxSpeedMps    這段的速度上限，單位 m/s
     * @param dtSec          這圈的 dt，單位 s
     * @return 目標速度，單位 m/s（≥ 0）
     */
    public static double approachSpeedMps(double distanceMeters, double lastSpeedMps, double maxSpeedMps,
                                          double dtSec, AutoGains g) {
        if (!(distanceMeters > 0.0)) {
            return 0.0;
        }
        // 6-1 最後幾公分的收斂 / 減速曲線 / 這段上限
        double speedMps = Math.min(g.kPTranslation * distanceMeters,
                Math.min(Math.sqrt(2.0 * g.maxDecelMps2 * distanceMeters), maxSpeedMps));
        // 6-2 加速限制：只限制往上，減速交給 √(2ad)
        speedMps = Math.min(speedMps, Math.max(0.0, lastSpeedMps) + g.maxAccelMps2 * dtSec);
        return Math.max(0.0, speedMps);
    }

    // =====================================================================
    // 7. 段逾時估計（CurveFollower 也用）
    // =====================================================================

    /**
     * 段逾時時間 = 預估時間 × kSegmentTimeoutScale + kSegmentTimeoutExtraSec（鎖死常數，不給調參工具改）
     *   預估時間 = max(平移梯形時間, 朝向梯形時間) + pathEndTimeoutSec
     *   - 平移：距離 / 速度 + 加速段 v / (2a) + 減速段 v / (2d)（短距離時是高估，比較安全）
     *   - 朝向：角度 / ω + ω / α
     * ! 速度上限、加速度等為 0 時預估是無限大，等於沒有段逾時
     *
     * @param distanceMeters  這段要走的距離（直線距離或曲線長），單位 m
     * @param headingDeltaRad 這段要轉的角度，單位 rad（取絕對值）
     * @param maxSpeedMps     這段的速度上限，單位 m/s
     * @return 段逾時時間，單位 s
     */
    public static double estimateTimeoutSec(double distanceMeters, double headingDeltaRad,
                                            double maxSpeedMps, AutoGains g) {
        // 7-1 平移梯形時間
        double translationSec = 0.0;
        if (distanceMeters > 0.0) {
            if (maxSpeedMps > 0.0 && g.maxAccelMps2 > 0.0 && g.maxDecelMps2 > 0.0) {
                translationSec = distanceMeters / maxSpeedMps
                        + maxSpeedMps / (2.0 * g.maxAccelMps2)
                        + maxSpeedMps / (2.0 * g.maxDecelMps2);
            } else {
                translationSec = Double.POSITIVE_INFINITY;
            }
        }
        // 7-2 朝向梯形時間
        double headingSec = 0.0;
        double absHeadingRad = Math.abs(headingDeltaRad);
        if (absHeadingRad > 0.0) {
            double maxOmegaRadPerSec = AutoConstants.kMaxAngularSpeedRadiansPerSecond;
            headingSec = absHeadingRad / maxOmegaRadPerSec
                    + maxOmegaRadPerSec / AutoConstants.kMaxAngularAccelerationRadiansPerSecondSquared;
        }
        // 7-3 加上尾端逾時，再乘倍數加寬限
        double estimateSec = Math.max(translationSec, headingSec) + AutoConstants.kPathEndTimeoutSec;
        double timeoutSec = estimateSec * AutoConstants.kSegmentTimeoutScale + AutoConstants.kSegmentTimeoutExtraSec;
        return Double.isNaN(timeoutSec) ? Double.POSITIVE_INFINITY : timeoutSec;
    }
}
