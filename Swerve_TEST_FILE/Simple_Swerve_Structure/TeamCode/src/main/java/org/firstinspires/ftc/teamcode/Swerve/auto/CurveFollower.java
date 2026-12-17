package org.firstinspires.ftc.teamcode.Swerve.auto;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;

/**
 * 曲線跟隨（計畫 2-2）：距離參數化，不計時
 *
 *   內含一個 DriveToPoseController，兩者共用同一個朝向控制器（L9）。
 *
 *   每圈：
 *     s    = curve.findClosestSMeters(目前位置, 上一圈的 s)
 *     剩餘 = 曲線長 − s
 *     速度 = min(速度表(s), DriveToPoseController.approachSpeedMps(剩餘, 上次速度, 速度上限, dt))
 *     平移 = 速度 × 切線 + kPCrossTrack × (曲線上最近點 − 目前位置)，整體長度 clamp 到速度上限
 *     朝向 = 共用規則 A，目標 = 這段終點車頭角度（整段慢慢轉過去）
 *   剩餘 < curveHandoffMeters → 交給內部 DriveToPose 停穩：
 *     setTarget(終點, 速度上限, keepHeadingController = true) + 上次速度沿用 → 速度與角速度連續
 *   段逾時（被擋住保護）：整段（含交接後）從第一圈開始計時，
 *     逾時時間用曲線長與要轉的角度估計（DriveToPoseController.estimateTimeoutSec），超過就算到點
 *
 * 單位：位置 m、角度 rad、速度 m/s、時間 s。
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 設定路徑
 *   4. 每圈計算
 *   5. 到點判定 / 讀取狀態
 */
public final class CurveFollower {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 調參值與內部 DriveToPose（朝向控制器也在它裡面）
    private final AutoGains gains;
    private final DriveToPoseController driveToPose;

    // 1-2 這段的路徑
    private BezierCurve curve = null;
    private double endHeadingRad = 0.0;          // 終點車頭角度，單位 rad
    private double maxSpeedMps = 0.0;            // 這段的速度上限，單位 m/s
    private Pose2d endPose = null;               // 終點（m, rad），交接時用

    // 1-3 狀態
    private double sMeters = 0.0;                // 沿曲線的進度，單位 m
    private double lastSpeedMps = 0.0;           // 上一圈沿切線的速度，單位 m/s
    private double crossTrackErrorMeters = 0.0;  // 有號偏離：車子在曲線左邊為正，單位 m
    private boolean handedOff = false;
    private boolean headingStartPending = false;

    // 1-4 段逾時（被擋住保護，整段含交接後）
    private double segmentTimeoutSec = Double.POSITIVE_INFINITY; // 單位 s（第一圈估計）
    private double segmentSec = 0.0;                             // 這段已經跑了多久，單位 s

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public CurveFollower(AutoGains gains) {
        if (gains == null) {
            throw new IllegalArgumentException("gains 不可為 null");
        }
        this.gains = gains;
        this.driveToPose = new DriveToPoseController(gains);
    }

    // =====================================================================
    // 3. 設定路徑
    // =====================================================================

    /**
     * @param curve         這段曲線（起點應該是目前位置 / 上一段終點）
     * @param endHeadingRad 終點車頭角度，單位 rad
     * @param maxSpeedMps   這段的速度上限，單位 m/s
     *   - s 歸 0；朝向控制器在第一圈 calculate() 用量到的朝向重新 start
     *   - 上次速度歸 0：新的一段一定從靜止開始
     */
    public void setPath(BezierCurve curve, double endHeadingRad, double maxSpeedMps) {
        if (curve == null) {
            throw new IllegalArgumentException("curve 不可為 null");
        }
        if (!(maxSpeedMps >= 0.0) || Double.isInfinite(maxSpeedMps)) {
            throw new IllegalArgumentException("maxSpeedMps 必須是 ≥ 0 的有限數字：" + maxSpeedMps);
        }
        this.curve = curve;
        this.endHeadingRad = endHeadingRad;
        this.maxSpeedMps = maxSpeedMps;
        // * 終點直接用最後一個控制點（不經過取樣內插，沒有浮點誤差）
        double[][] points = curve.getControlPointsMeters();
        double[] endPoint = points[points.length - 1];
        this.endPose = new Pose2d(endPoint[0], endPoint[1], endHeadingRad);

        sMeters = 0.0;
        lastSpeedMps = 0.0;
        crossTrackErrorMeters = 0.0;
        handedOff = false;
        headingStartPending = true;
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
        if (curve == null || currentPose == null) {
            return FieldSpeeds.zero();
        }
        double dtClampedSec = AutoMath.clampDtSec(dtSec);

        // 4-0 段逾時計時（交接前後都算；用 clamp 後的 dt，逾時只會延後，不會提早）
        segmentSec += dtClampedSec;

        // 4-1 已交接：整段交給 DriveToPose
        if (handedOff) {
            return driveToPose.calculate(currentPose, dtClampedSec);
        }

        double xMeters = currentPose.getX();
        double yMeters = currentPose.getY();
        double headingRad = currentPose.getHeading();
        HeadingController headingController = driveToPose.getHeadingController();

        // 4-2 朝向控制器：這段第一圈用量到的朝向開始（目標 = 終點車頭角度，只展開一次）
        if (headingStartPending) {
            headingController.start(headingRad, endHeadingRad);
            headingStartPending = false;
            // 4-2-1 段逾時：用曲線長與要轉的角度估計
            segmentTimeoutSec = DriveToPoseController.estimateTimeoutSec(curve.getLengthMeters(),
                    AutoMath.angleWrapRad(endHeadingRad - headingRad), maxSpeedMps, gains);
        }

        // 4-3 進度與剩餘距離（只往前找）
        sMeters = curve.findClosestSMeters(xMeters, yMeters, sMeters);
        double remainingMeters = curve.getLengthMeters() - sMeters;

        // 4-4 交接：剩餘 < curveHandoffMeters → DriveToPose 停穩
        // * 朝向控制器不 reset、上次速度沿用 → 速度與角速度都連續（L9）
        if (remainingMeters < AutoConstants.kCurveHandoffMeters) {
            driveToPose.setTarget(endPose, maxSpeedMps, true);
            driveToPose.setLastSpeedMps(lastSpeedMps);
            handedOff = true;
            return driveToPose.calculate(currentPose, dtClampedSec);
        }

        // 4-5 速度：速度表（彎道 + 終點減速）與 DriveToPose 同一條公式取小
        double speedMps = Math.min(curve.getMaxSpeedMps(sMeters),
                DriveToPoseController.approachSpeedMps(remainingMeters, lastSpeedMps, maxSpeedMps, dtClampedSec, gains));
        speedMps = Math.max(0.0, speedMps);
        lastSpeedMps = speedMps;

        // 4-6 平移 = 沿切線 + 拉回曲線
        double[] tangent = curve.getTangent(sMeters);
        double[] closest = curve.getPointMeters(sMeters);
        double errXMeters = closest[0] - xMeters;
        double errYMeters = closest[1] - yMeters;
        // 有號偏離：切線 × (車子 − 最近點)，車子在曲線左邊為正
        crossTrackErrorMeters = tangent[0] * (-errYMeters) - tangent[1] * (-errXMeters);
        double vxMps = speedMps * tangent[0] + gains.kPCrossTrack * errXMeters;
        double vyMps = speedMps * tangent[1] + gains.kPCrossTrack * errYMeters;

        // 4-7 整體向量長度 clamp 到這段速度上限
        double normMps = Math.hypot(vxMps, vyMps);
        if (normMps > maxSpeedMps && normMps > 0.0) {
            double scale = maxSpeedMps / normMps;
            vxMps *= scale;
            vyMps *= scale;
        }

        // 4-8 朝向（共用規則 A）
        double omegaRadPerSec = headingController.calculate(headingRad, dtClampedSec);

        return new FieldSpeeds(vxMps, vyMps, omegaRadPerSec);
    }

    // =====================================================================
    // 5. 到點判定 / 讀取狀態
    // =====================================================================

    /** 已交接給 DriveToPose 而且 DriveToPose 到點（停滿 settleTimeSec 或尾端逾時），或整段逾時 */
    public boolean atTarget() {
        return (handedOff && driveToPose.atTarget()) || isSegmentTimedOut();
    }

    /** true = 段逾時：從這段第一圈算起超過 getSegmentTimeoutSec()（多半是被擋住） */
    public boolean isSegmentTimedOut() {
        return curve != null && segmentSec >= segmentTimeoutSec;
    }

    /** 這段已經跑了多久，單位 s */
    public double getSegmentSec() {
        return segmentSec;
    }

    /** 這段的逾時時間，單位 s（還沒估計時為無限大） */
    public double getSegmentTimeoutSec() {
        return segmentTimeoutSec;
    }

    public boolean isHandedOff() {
        return handedOff;
    }

    /** 沿曲線的進度 s，單位 m */
    public double getProgressMeters() {
        return sMeters;
    }

    /** 沿曲線剩餘距離，單位 m */
    public double getRemainingMeters() {
        return curve == null ? 0.0 : curve.getLengthMeters() - sMeters;
    }

    /** 有號偏離（車子在曲線左邊為正），單位 m；交接後為最後一次曲線上的值 */
    public double getCrossTrackErrorMeters() {
        return crossTrackErrorMeters;
    }

    /** 上一圈沿切線的速度，單位 m/s（交接後看 DriveToPose 的值） */
    public double getLastSpeedMps() {
        return handedOff ? driveToPose.getLastSpeedMps() : lastSpeedMps;
    }

    public DriveToPoseController getDriveToPose() {
        return driveToPose;
    }

    public BezierCurve getCurve() {
        return curve;
    }
}
