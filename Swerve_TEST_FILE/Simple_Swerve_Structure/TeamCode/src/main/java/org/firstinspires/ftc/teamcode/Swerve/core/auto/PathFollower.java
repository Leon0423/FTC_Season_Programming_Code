package org.firstinspires.ftc.teamcode.Swerve.core.auto;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;

/**
 * 路徑跟隨：直線、曲線、折線、原地轉都用這一套
 *
 * 每段出發：先只轉輪子，轉到出發方向後驅動馬達才開始出力（isAligning()）
 *
 * 每圈做的事：
 *   1. 找出車子走到路徑的哪裡（進度）
 *   2. 沿路徑方向：照速度表走，加速與減速都有上限
 *   3. 往路徑靠：偏離多少就往回拉多少
 *   4. 車頭：照進度查出現在該朝哪裡，交給 HeadingController
 *   5. 最後 3 cm：鎖住輪子方向，只前後微調，輪子才不會在終點亂轉
 *   6. 判斷到點或逾時
 *
 * * 純計算：不碰硬體、不讀時鐘，模擬和實車跑的是同一份程式
 * ! 一定要給「實際車速」：減速和停穩都靠它，不然會衝過頭
 *
 * 單位：m、rad、s；座標與速度都是場地座標
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 每段開始
 *   4. 每圈計算
 *   5. 沿路徑走
 *   6. 最後 3 cm
 *   7. 到點與逾時
 *   8. 讀取狀態
 *   9. 內部類別 HeadingController：車頭朝向控制
 *   10. 內部類別 AutoGains：要調的 5 個值
 *   11. 內部類別 FieldSpeeds：算出來的速度
 */
public final class PathFollower {

    /** RUNNING 行駛中、ARRIVED 到點、PASSED 通過、END_TIMEOUT 尾端逾時、SEGMENT_TIMEOUT 段逾時（沒到點） */
    public enum Result { RUNNING, ARRIVED, PASSED, END_TIMEOUT, SEGMENT_TIMEOUT }

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 鎖死的小參數（不調）
    private static final double kSpeedFeedback = 0.8;                 // 無單位：實際比計畫慢 1，就多給 0.8
    // * 馬達反應慢，只靠回饋會一直落後：加速時多給「加速度 × 延遲」（平移用手動同一個 kDriveLagSec，旋轉用這個）
    // ! 旋轉只補一半：實際延遲約 0.2 s，全補的話車子重或地板滑時會轉過頭，剩下的交給 kSpeedFeedback 與 kPTheta
    private static final double kTurnLagSec = 0.10;           // 單位 s
    private static final double kBlockedMps = 0.6;            // 單位 m/s：實際比計畫慢這麼多 = 被擋住
    // * 起步要對得很準（ModuleConstants 1-2-2）；途中只要不差太多就繼續加速，不然過彎會一直頓
    private static final double kStartScale = Math.cos(ModuleConstants.kStartAlignedRad);   // 無單位：對準程度（1 = 全對準）到這裡才出發
    private static final double kWheelsAlignedScale = 0.80;   // 無單位：途中對準程度低於這裡就先不加速
    private static final double kCrawlMps = 0.02;             // 單位 m/s：途中等輪子時只給方向，車子不會動
    private static final double kFinalMeters = 0.03;          // 單位 m：最後這段鎖住輪子方向
    private static final double kFinalMaxMps = 0.30;          // 單位 m/s：最後 3 cm 的速度上限
    private static final double kRestartMeters = 0.015;       // 單位 m：停好後被推開超過這麼多才再動
    private static final double kStoppedMps = 0.10;           // 單位 m/s：比這慢才算停穩
    private static final double kStuckMps = 0.05;             // 單位 m/s：比這慢就當成推不動了
    private static final double kStuckRadPerSec = 0.10;       // 單位 rad/s：車頭也比這慢，才算推不動
    private static final double kStuckMeters = 0.05;          // 單位 m：離終點這麼近才算尾端逾時
    private static final double kPassMps = 0.20;              // 單位 m/s：急轉彎的 passThrough，慢到這裡就接下一段
    private static final double kPassHeadingRad = Math.toRadians(5.0);

    // 1-2 元件
    private final AutoGains gains;
    private final HeadingController headingController;
    private PathSegment segment;
    private SampledPath path;

    // 1-3 行駛狀態
    private boolean firstCycle;
    private boolean aligning;             // true = 還沒出發，只轉輪子、不出力
    private double progressMeters;        // 沿路徑走了多遠
    private double remainingMeters;       // 沿路徑還剩多遠
    private double plannedMps;            // 計畫速度
    private double correctionXMps;        // 往路徑靠的速度
    private double correctionYMps;
    private double headingOffsetRad;      // 路徑表朝向 → 連續朝向要加幾圈（2π 的倍數）
    private boolean finalApproach;        // true = 在最後 3 cm
    private boolean resting;              // true = 已停好，不出力
    private double axisX, axisY;          // 最後 3 cm 鎖住的方向（單位向量）

    // 1-4 這圈的量測與輸出
    private double xMeters, yMeters, velXMps, velYMps;
    private double distanceToEndMeters;   // 離終點的直線距離
    private double lateralMeters;         // 偏離路徑多少，左正右負
    private double commandXMps, commandYMps;
    private double goalRad, goalRadPerSec;

    // 1-5 終點（m）：通常就是這段的終點，原地轉可能是車子現在的位置
    private double targetX, targetY;
    private static final double kTurnHereMeters = 0.05;       // 單位 m：原地轉的點離這麼遠，就在現在的位置轉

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
        // * 上一段被擋住沒走到：「原地轉」就真的原地轉，不要一邊轉一邊開去追那一點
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

    /**
     * @param pose           現在的位置與朝向
     * @param velXMps        實際車速（場地座標）
     * @param velYMps        實際車速（場地座標）
     * @param omegaRadPerSec 實際角速度
     * @param wheelScale     輪子對準程度 0 ~ 1（swerve.getLastDriveScale()）
     * @param dtSec          這圈經過多久
     * @return 場地座標速度命令
     */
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

        // 4-2 起步：輪子轉到出發方向才出力；途中又歪掉（例如被撞）則是先不加速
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

        // 5-1 計畫速度：速度表與停車速度取小的；加速有上限，輪子沒對準就先不加速
        double wantedMps = Math.min(path.getMaxSpeedMps(progressMeters), SwerveMath.approachSpeed(remainingMeters,
                gains.kPTranslation, path.getAccelLimitMps2(gains.maxDecelMps2, progressMeters)));
        // * 比計畫慢很多 = 被擋住：從現在的速度重新慢慢加速，不然一放開就會暴衝
        if (plannedMps - actualMps > kBlockedMps) plannedMps = Math.max(0.0, actualMps);
        double speedUp = wheelsReady ? path.getAccelLimitMps2(gains.maxAccelMps2, progressMeters) * dtSec : 0.0;
        double slowDown = 2.0 * gains.maxDecelMps2 * dtSec;   // 速度表已經照減速度排好，這裡只擋突然的跳動
        double lastPlannedMps = plannedMps;
        plannedMps = SwerveMath.clamp(wantedMps, Math.max(0.0, plannedMps - slowDown), plannedMps + speedUp);
        double accelMps2 = dtSec > 0.0 ? Math.max(0.0, plannedMps - lastPlannedMps) / dtSec : 0.0;   // 減速有煞車，不用補

        // 5-2 加速時先多給一點；實際比計畫慢就多給、比計畫快就少給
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

        // 5-4 車頭跟著「進度」轉：車子慢，車頭也慢；車子停，車頭也停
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

    /** 鎖住現在的行進方向；原地轉一開始就是「已停好」 */
    private void startFinalApproach() {
        finalApproach = true;
        double endTangentRad = path.tangentRad[path.count - 1];
        axisX = Math.cos(endTangentRad);
        axisY = Math.sin(endTangentRad);
        resting = segment.isTurn();
    }

    /** 只沿鎖住的方向前後微調，進到 5 mm 就不出力；被推開 1.5 cm 以上才重新瞄準終點 */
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
        // * 車頭還在往目標轉就不算，否則被抓住再放開時會提早結束；起步對輪本來就不會動，也不算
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

    /** 照計畫跑完 segment 大約幾秒，不含停穩與動作等待（畫路線的網頁用）；startHeadingRad = 這段開始時的車頭 */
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
     *
     * 兩層：
     *   1. 目標朝向由 PathFollower 依「路徑進度」給（原地轉 = 直接給終點朝向）
     *   2. 這裡有一個「規劃朝向」去追目標，角速度和角加速度都有上限，所以原地轉也會緩加速、緩減速
     *   輸出 = 規劃角速度 + 加速提前量 + kPTheta × (規劃朝向 − 實際朝向) + 角速度修正
     *
     * ! 朝向一律用「連續值」（轉過 180° 不會跳成 −180°），不然誤差會突然多一整圈，車子會反轉
     *
     * 單位：rad、rad/s、s
     */
    private static final class HeadingController {

        // 9-1 鎖死的小參數（不調）
        private static final double kSettleRestartScale = 3.0;                    // 停下後，誤差超過死區的 3 倍（1.5°）才再動
        private static final double kPlanDoneRad = Math.toRadians(0.3);           // 單位 rad：規劃離目標這麼近就算走完
        private static final double kBlockedRad = Math.toRadians(30.0);           // 單位 rad：實際比計畫落後這麼多 = 被卡住
        private static final double kSteadyRadPerSec = 0.02;                      // 單位 rad/s：目標轉得比這慢就算停住
        private static final double kAimRadPerSec = 0.1;                          // 單位 rad/s：只給輪子方向，不會真的轉動車子

        // 9-2 調參值
        private final AutoGains gains;

        // 9-3 狀態
        private double lastHeadingRad;          // 上一圈的感測器朝向（−π ~ π）
        private double continuousRad;           // 連續朝向
        private double plannedRad;              // 規劃朝向
        private double plannedRadPerSec;        // 規劃角速度
        private double goalRad;                 // 目標朝向（連續值）
        private boolean resting = false;        // true = 已轉到位，不出力

        HeadingController(AutoGains gains) {
            this.gains = gains;
        }

        /** 從現在的朝向和角速度開始規劃（不停車接下一段時才不會頓一下） */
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

        /**
         * @param headingRad      實際朝向（感測器，−π ~ π）
         * @param omegaRadPerSec  實際角速度
         * @param goalRad         目標朝向（連續值）
         * @param goalRadPerSec   目標朝向自己的轉速（跟著路徑進度轉）
         * @param wheelsReady     輪子是否已經轉到要走的方向
         * @param aligning        true = 還沒出發，輸出只拿來決定輪向
         * @return 角速度命令 (rad/s，逆時針為正)
         */
        double calculate(double headingRad, double omegaRadPerSec, double goalRad, double goalRadPerSec,
                         boolean wheelsReady, boolean aligning, double dtSec) {
            // 9-4 連續朝向
            continuousRad += SwerveMath.angleWrapRad(headingRad - lastHeadingRad);
            lastHeadingRad = headingRad;
            this.goalRad = goalRad;
            // * 比計畫落後很多 = 被卡住：從現在的朝向重新慢慢轉，不然一放開就會甩過去
            if (Math.abs(plannedRad - continuousRad) > kBlockedRad) {
                plannedRad = continuousRad;
                plannedRadPerSec = omegaRadPerSec;
            }
            double toGoRad = goalRad - plannedRad;

            // 9-5 輪子還沒轉好：先不動，只給一點點輸出讓輪子知道要轉到哪個方向
            boolean needTurn = Math.abs(toGoRad) > AutoConstants.kHeadingToleranceRad;
            if (aligning) {   // 還沒出發：從現在的朝向重新規劃，輪向照一出發的旋轉提前量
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

            // 9-7 到位：規劃走完而且誤差小 → 不出力；誤差變大才重新動，避免在目標附近一直抽動
            double errorRad = goalRad - continuousRad;
            double restRad = AutoConstants.kHeadingDeadbandRad * (resting ? kSettleRestartScale : 1.0);
            resting = isPlanDone() && Math.abs(goalRadPerSec) < kSteadyRadPerSec && Math.abs(errorRad) < restRad;
            if (resting) return 0.0;

            // 9-8 規劃角速度 + 加速提前量 + 朝向修正 + 角速度修正（轉得更快時才有提前量）
            boolean speedingUp = Math.abs(plannedRadPerSec) > Math.abs(lastPlannedRadPerSec);
            double leadRadPerSec = speedingUp && dtSec > 0.0
                    ? (plannedRadPerSec - lastPlannedRadPerSec) / dtSec * kTurnLagSec : 0.0;
            return plannedRadPerSec + leadRadPerSec
                    + gains.kPTheta * (plannedRad - continuousRad)
                    + kSpeedFeedback * (plannedRadPerSec - omegaRadPerSec);
        }

        /** 規劃已經走到目標（實際朝向可能還差一點） */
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

    /**
     * 自寫自動 要調的 5 個值（其他小參數都鎖死在 Constants.AutoConstants 與各控制器裡）
     *
     *   - 預設值來自 Constants.AutoConstants；調參網頁（core/tuning/SwerveTuner）改的是這份複製品
     *   - 調整順序與判斷方法寫在 Constants 4-2
     */
    public static final class AutoGains {

        public double maxAccelMps2;          // 單位 m/s²：起步加速度上限
        public double maxDecelMps2;          // 單位 m/s²：煞車減速度上限
        public double kPTranslation;         // 單位 (m/s) / m：位置誤差 → 速度
        public double kPTheta;               // 單位 (rad/s) / rad：朝向誤差 → 角速度
        public double maxLateralAccelMps2;   // 單位 m/s²：彎道的向心加速度上限，越小彎道越慢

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

    /** 場地座標的速度；送給 swerve.drive(vxMps, vyMps, omegaRadPerSec, true, dtSec) */
    public static final class FieldSpeeds {
        public final double vxMps;            // 場地 x 方向，單位 m/s
        public final double vyMps;            // 場地 y 方向，單位 m/s
        public final double omegaRadPerSec;   // 單位 rad/s，逆時針為正

        FieldSpeeds(double vxMps, double vyMps, double omegaRadPerSec) {
            this.vxMps = vxMps;
            this.vyMps = vyMps;
            this.omegaRadPerSec = omegaRadPerSec;
        }
    }
}
