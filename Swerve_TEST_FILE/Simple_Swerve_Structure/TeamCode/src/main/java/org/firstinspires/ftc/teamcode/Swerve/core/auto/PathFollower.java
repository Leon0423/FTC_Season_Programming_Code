package org.firstinspires.ftc.teamcode.Swerve.core.auto;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;

/**
 * 路徑跟隨：直線、曲線、折線、原地轉都用這一套
 * ! 一定要給「實際車速」：減速和停穩都靠它，不然會衝過頭
 */
public final class PathFollower {

    /** RUNNING 行駛中、ARRIVED 到點、PASSED 通過、END_TIMEOUT 尾端逾時、SEGMENT_TIMEOUT 段逾時（沒到點） */
    public enum Result { RUNNING, ARRIVED, PASSED, END_TIMEOUT, SEGMENT_TIMEOUT }

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 鎖死的小參數（不調）
    private static final double kSpeedFeedback = 0.8;
    // ! 旋轉只補一半：實際延遲約 0.2 s，全補的話車子重或地板滑時會轉過頭，剩下的交給 kSpeedFeedback 與 kPTheta
    private static final double kTurnLagSec = 0.10;
    private static final double kBlockedMps = 0.6;
    private static final double kStartScale = Math.cos(ModuleConstants.kStartAlignedRad);
    private static final double kWheelsAlignedScale = 0.80;
    private static final double kCrawlMps = 0.02;             // 途中等輪子時只給方向
    private static final double kFinalMeters = 0.03;          // 最後這段鎖住輪子方向
    private static final double kFinalMaxMps = 0.30;          // 最後 3 cm 的速度上限
    private static final double kRestartMeters = 0.015;       // 停好後被推開超過這麼多才再動
    private static final double kStoppedMps = 0.10;           // 比這慢才算停穩
    private static final double kStuckMps = 0.05;             // 比這慢就當成推不動了
    private static final double kStuckRadPerSec = 0.10;       // 車頭也比這慢
    private static final double kStuckMeters = 0.05;          // 離終點這麼近才算尾端逾時
    private static final double kPassMps = 0.20;
    private static final double kPassHeadingRad = Math.toRadians(5.0);

    // 1-2 元件
    private final AutoGains gains;
    private final HeadingController headingController;
    private PathSegment segment;
    private SampledPath path;

    // 1-3 行駛狀態
    private boolean firstCycle;
    private boolean aligning;             // true = 還沒出發
    private double progressMeters;        // 沿路徑走了多遠
    private double remainingMeters;       // 沿路徑還剩多遠
    private double plannedMps;            // 計畫速度
    private double correctionXMps;        // 往路徑靠的速度
    private double correctionYMps;
    private double headingOffsetRad;
    private boolean finalApproach;        // true = 在最後 3 cm
    private boolean resting;              // true = 已停好
    private double axisX, axisY;

    // 1-4 這圈的量測與輸出
    private double xMeters, yMeters, velXMps, velYMps;
    private double distanceToEndMeters;   // 離終點的直線距離
    private double lateralMeters;         // 偏離路徑多少，左正右負
    private double commandXMps, commandYMps;
    private double goalRad, goalRadPerSec;

    // 1-5 終點（m）：通常就是這段的終點，原地轉可能是車子現在的位置
    private double targetX, targetY;
    private static final double kTurnHereMeters = 0.05;       // 原地轉的點離這麼遠

    // 1-6 計時與結果
    private double elapsedSec, timeoutSec, alignSec, settleSec, stuckSec;
    private Result result = Result.RUNNING;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public PathFollower(AutoGains gains) {
        this.gains = gains;
        headingController = new HeadingController(gains);
    }

    // =====================================================================
    // 3. 每段開始
    // =====================================================================

    /** 換一段新的路徑，全部狀態歸零 */
    public void setSegment(PathSegment segment) {
        this.segment = segment;
        path = segment.path;
        firstCycle = aligning = true;
        progressMeters = plannedMps = correctionXMps = correctionYMps = 0.0;
        finalApproach = resting = false;
        elapsedSec = alignSec = settleSec = stuckSec = 0.0;
        result = Result.RUNNING;
    }

    /** 第一圈：從車子現在的朝向與速度接上去，並算出段逾時 */
    private void begin(double headingRad, double omegaRadPerSec) {
        firstCycle = false;
        headingController.start(headingRad, omegaRadPerSec);
        targetX = segment.targetPose.getX();
        targetY = segment.targetPose.getY();
        if (segment.isTurn() && Math.hypot(targetX - xMeters, targetY - yMeters) > kTurnHereMeters) {
            targetX = xMeters;
            targetY = yMeters;
        }
        double turns = Math.round((headingRad - path.headingRad[0]) / (2.0 * Math.PI));
        headingOffsetRad = 2.0 * Math.PI * turns;
        double startTangentRad = path.getStartTangentRad();
        plannedMps = segment.isTurn() ? 0.0
                : Math.max(0.0, velXMps * Math.cos(startTangentRad) + velYMps * Math.sin(startTangentRad));

        double driveSec = path.getPlannedSec(gains.maxAccelMps2);
        double turnSec = HeadingController.plannedSec(Math.abs(endHeadingRad() - headingRad));
        timeoutSec = (Math.max(driveSec, turnSec) + AutoConstants.kPathEndTimeoutSec)
                * AutoConstants.kSegmentTimeoutScale + AutoConstants.kSegmentTimeoutExtraSec;
    }

    private double endHeadingRad() {
        return path.headingRad[path.count - 1] + headingOffsetRad;
    }

    // =====================================================================
    // 4. 每圈計算
    // =====================================================================

    public FieldSpeeds calculate(Pose2d pose, double velXMps, double velYMps, double omegaRadPerSec,
                                 double wheelScale, double dtSec) {
        // 4-1 量測
        xMeters = pose.getX();
        yMeters = pose.getY();
        this.velXMps = velXMps;
        this.velYMps = velYMps;
        boolean startReady = !firstCycle && wheelScale >= kStartScale;   // 第一圈的對準程度還是上一段的
        boolean wheelsReady = !firstCycle && wheelScale >= kWheelsAlignedScale;
        if (firstCycle) begin(pose.getHeading(), omegaRadPerSec);
        elapsedSec += dtSec;
        progressMeters = path.findProgress(xMeters, yMeters, progressMeters);
        remainingMeters = path.lengthMeters - progressMeters;
        distanceToEndMeters = Math.hypot(targetX - xMeters, targetY - yMeters);

        // 4-2 起步：輪子轉到出發方向才出力
        if (aligning || (!wheelsReady && plannedMps < kStuckMps)) alignSec += dtSec;
        boolean waitedTooLong = alignSec > ModuleConstants.kStartAlignMaxSec;
        if (aligning && startReady) alignSec = 0.0;
        aligning &= !startReady && !waitedTooLong;
        wheelsReady = !aligning && (wheelsReady || waitedTooLong);

        // 4-3 平移
        if (!finalApproach && remainingMeters < kFinalMeters && plannedMps < kFinalMaxMps) startFinalApproach();
        if (finalApproach) {
            holdEnd();
        } else {
            followPath(wheelsReady, dtSec);
        }

        // 4-4 朝向
        double omega = headingController.calculate(pose.getHeading(), omegaRadPerSec,
                goalRad, goalRadPerSec, wheelsReady, aligning, dtSec);

        // 4-5 到點了沒
        updateResult(omegaRadPerSec, dtSec);
        return new FieldSpeeds(commandXMps, commandYMps, omega);
    }

    // =====================================================================
    // 5. 沿路徑走
    // =====================================================================

    private void followPath(boolean wheelsReady, double dtSec) {
        double tangentRad = path.getTangentRad(progressMeters);
        double forwardX = Math.cos(tangentRad), forwardY = Math.sin(tangentRad);
        double actualMps = velXMps * forwardX + velYMps * forwardY;

        goalRad = path.getHeadingRad(progressMeters) + headingOffsetRad;

        // 5-0 還沒出發：只給「一出發馬上會用到的方向」，也就是平移、旋轉兩個加速提前量的合成
        if (aligning) {
            double accel = path.getAccelLimitMps2(gains.maxAccelMps2, progressMeters);
            plannedMps = 0.0;
            commandXMps = accel * OIConstants.kDriveLagSec * forwardX;
            commandYMps = accel * OIConstants.kDriveLagSec * forwardY;
            goalRadPerSec = path.getHeadingRate(progressMeters) * accel * kTurnLagSec;
            return;
        }

        // 5-1 計畫速度：速度表與停車速度取小的
        double wantedMps = Math.min(path.getMaxSpeedMps(progressMeters), SwerveMath.approachSpeed(remainingMeters,
                gains.kPTranslation, path.getAccelLimitMps2(gains.maxDecelMps2, progressMeters)));
        if (plannedMps - actualMps > kBlockedMps) plannedMps = Math.max(0.0, actualMps);
        double speedUp = wheelsReady ? path.getAccelLimitMps2(gains.maxAccelMps2, progressMeters) * dtSec : 0.0;
        double slowDown = 2.0 * gains.maxDecelMps2 * dtSec;
        double lastPlannedMps = plannedMps;
        plannedMps = SwerveMath.clamp(wantedMps, Math.max(0.0, plannedMps - slowDown), plannedMps + speedUp);
        double accelMps2 = dtSec > 0.0 ? Math.max(0.0, plannedMps - lastPlannedMps) / dtSec : 0.0;   // 減速有煞車，不用補

        // 5-2 加速時先多給一點
        double forwardMps = kCrawlMps;
        if (wheelsReady || plannedMps > kStuckMps) {
            forwardMps = Math.max(kCrawlMps, plannedMps + accelMps2 * OIConstants.kDriveLagSec
                    + kSpeedFeedback * (plannedMps - actualMps));
        }

        // 5-3 往路徑靠：速度跟停車公式一樣，而且不會突然變化
        // ! 不能比這條路徑最快的速度還快：寫了 .speed(0.3) 的地方，被推開後也不可以衝回來
        double offX = path.getX(progressMeters) - xMeters, offY = path.getY(progressMeters) - yMeters;
        lateralMeters = offX * forwardY - offY * forwardX;
        double offMeters = Math.hypot(offX, offY);
        double pull = offMeters < 1e-6 ? 0.0
                : Math.min(path.topSpeedMps, SwerveMath.approachSpeed(offMeters, gains.kPTranslation,
                        gains.maxLateralAccelMps2)) / offMeters;
        if (wheelsReady) changeCorrection(offX * pull, offY * pull, 2.0 * gains.maxLateralAccelMps2 * dtSec);

        commandXMps = forwardMps * forwardX + correctionXMps;
        commandYMps = forwardMps * forwardY + correctionYMps;

        // 5-4 車頭跟著「進度」轉：車子慢，車頭也慢
        goalRadPerSec = path.getHeadingRate(progressMeters) * Math.max(plannedMps, kCrawlMps);
    }

    /** 往路徑靠的速度，一圈最多改變 maxChangeMps */
    private void changeCorrection(double wantedXMps, double wantedYMps, double maxChangeMps) {
        double changeX = wantedXMps - correctionXMps, changeY = wantedYMps - correctionYMps;
        double change = Math.hypot(changeX, changeY);
        double scale = change > maxChangeMps ? maxChangeMps / change : 1.0;
        correctionXMps += changeX * scale;
        correctionYMps += changeY * scale;
    }

    // =====================================================================
    // 6. 最後 3 cm
    // =====================================================================

    /** 鎖住現在的行進方向 */
    private void startFinalApproach() {
        finalApproach = true;
        double endTangentRad = path.tangentRad[path.count - 1];
        axisX = Math.cos(endTangentRad);
        axisY = Math.sin(endTangentRad);
        resting = segment.isTurn();
    }

    /** 只沿鎖住的方向前後微調，進到 5 mm 就不出力 */
    private void holdEnd() {
        double toEndX = targetX - xMeters, toEndY = targetY - yMeters;
        if (resting && distanceToEndMeters > kRestartMeters) {
            resting = false;
            axisX = toEndX / distanceToEndMeters;
            axisY = toEndY / distanceToEndMeters;
        }
        double alongMeters = toEndX * axisX + toEndY * axisY;
        if (Math.abs(alongMeters) < AutoConstants.kPositionDeadbandMeters) resting = true;

        double commandMps = 0.0;
        plannedMps = 0.0;
        if (!resting) {
            double speed = SwerveMath.approachSpeed(Math.abs(alongMeters), gains.kPTranslation, gains.maxDecelMps2);
            plannedMps = Math.signum(alongMeters) * Math.min(kFinalMaxMps, speed);
            double actualMps = velXMps * axisX + velYMps * axisY;
            commandMps = plannedMps + kSpeedFeedback * (plannedMps - actualMps);
            if (commandMps * plannedMps < 0.0) commandMps = 0.0;   // 太快就放掉讓它停，不反轉輪子
        }
        commandXMps = commandMps * axisX;
        commandYMps = commandMps * axisY;
        goalRad = endHeadingRad();
        goalRadPerSec = 0.0;
    }

    // =====================================================================
    // 7. 到點與逾時
    // =====================================================================

    private void updateResult(double omegaRadPerSec, double dtSec) {
        double speedMps = Math.hypot(velXMps, velYMps);
        double headingErrorRad = Math.abs(getHeadingErrorRad());

        // 7-1 停穩：位置、朝向都在容許內，而且真的慢下來，連續維持一小段時間
        boolean settled = finalApproach && speedMps < kStoppedMps
                && distanceToEndMeters < AutoConstants.kPositionToleranceMeters
                && headingErrorRad < AutoConstants.kHeadingToleranceRad;
        settleSec = settled ? settleSec + dtSec : 0.0;

        // 7-2 尾端逾時：在終點旁邊推不動了，差一點點也接受
        boolean stuck = !aligning && speedMps < kStuckMps && Math.abs(omegaRadPerSec) < kStuckRadPerSec
                && remainingMeters < kStuckMeters && distanceToEndMeters < kStuckMeters
                && headingController.isPlanDone();
        if (stuck) stuckSec += dtSec;

        // 7-3 不用停穩的段：慢下來、位置和朝向差不多就接下一段
        // ! 要看沿路徑還剩多遠：繞一圈回到原點的路線，一開始就在終點旁邊
        boolean passed = !segment.settle && remainingMeters < kFinalMeters && speedMps < kPassMps
                && distanceToEndMeters < kFinalMeters && headingErrorRad < kPassHeadingRad;

        if (settleSec >= AutoConstants.kSettleTimeSec) {
            result = Result.ARRIVED;
        } else if (passed) {
            result = Result.PASSED;
        } else if (stuckSec >= AutoConstants.kPathEndTimeoutSec) {
            result = Result.END_TIMEOUT;
        } else if (elapsedSec >= timeoutSec) {
            result = Result.SEGMENT_TIMEOUT;
        }
    }

    // =====================================================================
    // 8. 讀取狀態
    // =====================================================================

    public Result getResult() {
        return result;
    }

    /** true = 還沒出發：輪子正在轉到出發方向，速度命令只拿來決定輪向，驅動馬達不可以出力 */
    public boolean isAligning() {
        return aligning;
    }

    /** true = 正在沿路徑行駛（不含起步對輪、最後 3 cm 與原地轉） */
    public boolean isDrivingPath() {
        return !aligning && !finalApproach;
    }

    /** 離終點的直線距離 (m) */
    public double getDistanceToEndMeters() {
        return distanceToEndMeters;
    }

    /** 離終點朝向還差多少 (rad)，逆時針為正 */
    public double getHeadingErrorRad() {
        return endHeadingRad() - headingController.getContinuousRad();
    }

    /** 離「現在該朝的方向」差多少 (rad)，逆時針為正 */
    public double getHeadingTrackErrorRad() {
        return headingController.getErrorRad();
    }

    /** 偏離路徑多少 (m)，左正右負 */
    public double getLateralErrorMeters() {
        return lateralMeters;
    }

    /** 計畫速度 (m/s) */
    public double getPlannedMps() {
        return plannedMps;
    }

    /** 沿路徑走了多遠 (m) */
    public double getProgressMeters() {
        return progressMeters;
    }

    /** 沿路徑還剩多遠 (m) */
    public double getRemainingMeters() {
        return remainingMeters;
    }

    public double getElapsedSec() {
        return elapsedSec;
    }

    /** 照計畫跑完 segment 大約幾秒，不含停穩與動作等待（畫路線的網頁用） */
    public static double plannedSec(PathSegment segment, double startHeadingRad, AutoGains gains) {
        return segment.isTurn() ? HeadingController.plannedSec(
                Math.abs(SwerveMath.angleWrapRad(segment.targetPose.getHeading() - startHeadingRad)))
                : segment.path.getPlannedSec(gains.maxAccelMps2);
    }

    /** 段逾時的時間 (s) */
    public double getTimeoutSec() {
        return timeoutSec;
    }

    // =====================================================================
    // 9. 內部類別 HeadingController：車頭朝向控制
    // =====================================================================

    /**
     * 車頭朝向控制
     * ! 朝向一律用「連續值」（轉過 180° 不會跳成 −180°），不然誤差會突然多一整圈，車子會反轉
     */
    private static final class HeadingController {

        // 9-1 鎖死的小參數（不調）
        private static final double kSettleRestartScale = 3.0;
        private static final double kPlanDoneRad = Math.toRadians(0.3);           // 規劃離目標這麼近就算走完
        private static final double kBlockedRad = Math.toRadians(30.0);
        private static final double kSteadyRadPerSec = 0.02;                      // 目標轉得比這慢就算停住
        private static final double kAimRadPerSec = 0.1;                          // 只給輪子方向

        // 9-2 調參值
        private final AutoGains gains;

        // 9-3 狀態
        private double lastHeadingRad;
        private double continuousRad;           // 連續朝向
        private double plannedRad;              // 規劃朝向
        private double plannedRadPerSec;        // 規劃角速度
        private double goalRad;                 // 目標朝向（連續值）
        private boolean resting = false;        // true = 已轉到位

        HeadingController(AutoGains gains) {
            this.gains = gains;
        }

        /** 從現在的朝向和角速度開始規劃 */
        void start(double headingRad, double omegaRadPerSec) {
            lastHeadingRad = headingRad;
            continuousRad = headingRad;
            plannedRad = headingRad;
            plannedRadPerSec = omegaRadPerSec;
            goalRad = headingRad;
            resting = false;
        }

        /** 轉 turnRad 大約要幾秒（角速度先升後降），段逾時用 */
        static double plannedSec(double turnRad) {
            double maxOmega = AutoConstants.kMaxAngularSpeedRadiansPerSecond;
            double maxAlpha = AutoConstants.kMaxAngularAccelerationRadiansPerSecondSquared;
            boolean reachesMaxOmega = turnRad > maxOmega * maxOmega / maxAlpha;
            return reachesMaxOmega ? turnRad / maxOmega + maxOmega / maxAlpha : 2.0 * Math.sqrt(turnRad / maxAlpha);
        }

        double calculate(double headingRad, double omegaRadPerSec, double goalRad, double goalRadPerSec,
                         boolean wheelsReady, boolean aligning, double dtSec) {
            // 9-4 連續朝向
            continuousRad += SwerveMath.angleWrapRad(headingRad - lastHeadingRad);
            lastHeadingRad = headingRad;
            this.goalRad = goalRad;
            if (Math.abs(plannedRad - continuousRad) > kBlockedRad) {
                plannedRad = continuousRad;
                plannedRadPerSec = omegaRadPerSec;
            }
            double toGoRad = goalRad - plannedRad;

            // 9-5 輪子還沒轉好：先不動，只給一點點輸出讓輪子知道要轉到哪個方向
            boolean needTurn = Math.abs(toGoRad) > AutoConstants.kHeadingToleranceRad;
            if (aligning) {
                plannedRad = continuousRad;
                plannedRadPerSec = 0.0;
                double mostRadPerSec = AutoConstants.kMaxAngularAccelerationRadiansPerSecondSquared * kTurnLagSec;
                return needTurn ? Math.signum(toGoRad) * mostRadPerSec
                        : SwerveMath.clamp(goalRadPerSec, -mostRadPerSec, mostRadPerSec);
            }
            if (!wheelsReady && Math.abs(plannedRadPerSec) < 0.05) {
                return goalRadPerSec + (needTurn ? Math.signum(toGoRad) * kAimRadPerSec : 0.0);
            }

            // 9-6 規劃：朝目標走，角速度與角加速度都不超過上限
            double maxAlpha = AutoConstants.kMaxAngularAccelerationRadiansPerSecondSquared;
            double maxOmega = AutoConstants.kMaxAngularSpeedRadiansPerSecond;
            double wanted = goalRadPerSec
                    + Math.signum(toGoRad) * SwerveMath.approachSpeed(Math.abs(toGoRad), gains.kPTheta, maxAlpha);
            double lastPlannedRadPerSec = plannedRadPerSec;
            plannedRadPerSec += SwerveMath.clamp(SwerveMath.clamp(wanted, -maxOmega, maxOmega) - plannedRadPerSec,
                    -maxAlpha * dtSec, maxAlpha * dtSec);
            plannedRad += plannedRadPerSec * dtSec;

            // 9-7 到位：規劃走完而且誤差小 → 不出力
            double errorRad = goalRad - continuousRad;
            double restRad = AutoConstants.kHeadingDeadbandRad * (resting ? kSettleRestartScale : 1.0);
            resting = isPlanDone() && Math.abs(goalRadPerSec) < kSteadyRadPerSec && Math.abs(errorRad) < restRad;
            if (resting) return 0.0;

            // 9-8 規劃角速度 + 提前量 + 朝向修正 + 角速度修正
            // ! 目標不動時煞車也要提前量，不然會晚煞車、轉過頭再轉回來（原地 180° 多花約 0.2 s）
            // ! 邊走邊轉時目標一直在動，煞車提前量會讓車頭落後路線，所以只補加速
            boolean speedingUp = Math.abs(plannedRadPerSec) > Math.abs(lastPlannedRadPerSec);
            double leadRadPerSec = (speedingUp || goalRadPerSec == 0.0) && dtSec > 0.0
                    ? (plannedRadPerSec - lastPlannedRadPerSec) / dtSec * kTurnLagSec : 0.0;
            return plannedRadPerSec + leadRadPerSec
                    + gains.kPTheta * (plannedRad - continuousRad)
                    + kSpeedFeedback * (plannedRadPerSec - omegaRadPerSec);
        }

        boolean isPlanDone() {
            return Math.abs(goalRad - plannedRad) < kPlanDoneRad;
        }

        /** 目標 − 實際 (rad) */
        double getErrorRad() {
            return goalRad - continuousRad;
        }

        /** 連續朝向 (rad) */
        double getContinuousRad() {
            return continuousRad;
        }
    }

    // =====================================================================
    // 10. 內部類別 AutoGains：要調的 5 個值
    // =====================================================================

    /** 自寫自動 要調的 5 個值 */
    public static final class AutoGains {

        public double maxAccelMps2;          // 起步加速度上限
        public double maxDecelMps2;          // 煞車減速度上限
        public double kPTranslation;         // 單位 (m/s) / m，位置誤差 → 速度
        public double kPTheta;               // 單位 (rad/s) / rad，朝向誤差 → 角速度
        public double maxLateralAccelMps2;   // 彎道的向心加速度上限

        private AutoGains() {
        }

        /** 從 Constants.AutoConstants 複製一份 */
        public static AutoGains defaults() {
            AutoGains gains = new AutoGains();
            gains.maxAccelMps2 = AutoConstants.kMaxAccelerationMetersPerSecondSquared;
            gains.maxDecelMps2 = AutoConstants.kMaxDecelMetersPerSecondSquared;
            gains.kPTranslation = AutoConstants.kPTranslation;
            gains.kPTheta = AutoConstants.kPThetaController;
            gains.maxLateralAccelMps2 = AutoConstants.kMaxLateralAccelMps2;
            return gains;
        }
    }

    // =====================================================================
    // 11. 內部類別 FieldSpeeds：算出來的速度
    // =====================================================================

    /** 場地座標的速度 */
    public static final class FieldSpeeds {
        public final double vxMps;            // 場地 x 方向，單位 m/s
        public final double vyMps;            // 場地 y 方向，單位 m/s
        public final double omegaRadPerSec;   // 逆時針為正

        FieldSpeeds(double vxMps, double vyMps, double omegaRadPerSec) {
            this.vxMps = vxMps;
            this.vyMps = vyMps;
            this.omegaRadPerSec = omegaRadPerSec;
        }
    }
}
