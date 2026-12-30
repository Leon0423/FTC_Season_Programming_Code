package org.firstinspires.ftc.teamcode.Swerve.core.teleop;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;

/** 搖桿駕駛：搖桿 → 底盤速度 */
public final class JoystickDrive {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 駕駛視角：搖桿往前對應的場地方向
    private double driverForwardCos = Math.cos(TeleOpStartConstants.kDriverForwardHeadingRad);
    private double driverForwardSin = Math.sin(TeleOpStartConstants.kDriverForwardHeadingRad);

    // 1-2 輸出：送給 SwerveSubsystem.drive() 的速度
    public double vxMps, vyMps, omegaRadPerSec;

    // 1-3 中間值
    public double deadbandX, deadbandY, deadbandTurn;   // 死區後（-1 ~ 1）

    // 1-3-1 平順限制的參考速度 R（單位 m/s，座標跟輸出一樣）
    private static final double kMaxRefLeadMps = 0.3;
    private static final double kMaxPullMps2 = 2.5;     // R 被拉回的速度上限
    private static final double kTurnReserve = 0.48;
    private static final double kMinAimMps = 0.02;      // 煞車期間的最低速度命令
    // ! kMinAimMps 要大於 kMinDriveSpeedMps，不然模組會當成停車，輪子就不轉了
    public double refXMps, refYMps;
    // ! 煞車或急轉時抬頭 → 調小（停得比較遠、轉彎弧比較大）；太大等於沒限制。範圍 2 ~ 9 m/s²
    public double maxDecelMps2 = OIConstants.kTeleMaxDecelMps2;
    // ! 起步時抬頭 → 調小（加速慢一點）。範圍 2 ~ 9 m/s²
    public double maxAccelMps2 = OIConstants.kTeleMaxAccelMps2;
    private boolean driving = false;                    // true = 平移搖桿正在推

    // 1-3-2 搖桿全推的輪速（單位 m/s）
    // ! 用量到的 kS、kV 反推，全推才真的是功率 1.0；用馬達規格的空轉轉速算，只會給到 0.96
    private static final double kFullStickMps = DriveConstants.kMaxAchievableSpeedMps;

    // 1-4 速度百分比（全速 = 100%）
    private double driveSpeedPercent = OIConstants.kDriveSpeedStartPercent;
    private double turnSpeedPercent = OIConstants.kTurnSpeedStartPercent;

    // 1-5 Heading hold 狀態
    public double headingHoldKp = OIConstants.kHeadingHoldP;   // 單位 (rad/s) / rad
    private boolean headingHoldEnabled = OIConstants.kHeadingHoldEnabledDefault;
    private boolean holdingHeading = false;    // true = 正在鎖方向
    private double holdTargetRad = 0.0;        // 要鎖住的車頭方向
    private double releaseSec = 0.0;           // 放開旋轉搖桿後經過的時間
    private static final double kHoldAfterBrakeMps = 0.5;   // 放開平移後
    private double releasedScale = 0.0;
    private boolean wasSlow = false;           // true = 上一圈就已經轉得夠慢
    private boolean releaseJustReset = true;   // true = 剛呼叫 resetHeadingHold()

    // 1-6 Loop 計時
    private long lastLoopNanos = SwerveModule.nanoClock.getAsLong();
    private double lastDtSec = 0.0;

    // 1-7 路線修正
    private static final double kPathP = 4.0;                                // 單位 (m/s) / m
    private static final double kPathMaxTurnRad = Math.toRadians(20.0);      // 最多把行進方向轉這麼多
    private static final double kPathGiveUpMeters = 0.20;                    // 偏超過這麼多就放棄舊路線
    private static final double kPathNewStickRad = Math.toRadians(10.0);     // 搖桿轉超過這麼多 = 新路線
    private static final double kPathSettledMps = 0.15;                      // 側滑比這慢
    private static final double kPathMaxSettleSec = 0.6;                     // 換方向後最多等這麼久
    private static final double kPathMinMps = 0.3;                           // 剛起步時不要轉太大
    private boolean pathActive = false;        // true = 正在走一條路線
    private double pathOffMeters = 0.0;        // 離路線多遠
    private double pathWaitSec = 0.0;          // > 0 = 還在等側滑停下來
    private double pathDirX, pathDirY;
    private double pathLastX, pathLastY;       // 單位 m，上一圈的位置

    // =====================================================================
    // 2. 每圈計算
    // =====================================================================

    /**
     * 實車每圈呼叫：量這一圈的 dt，再算底盤速度
     * ! 一般 OpMode 要先呼叫 swerve.periodic()，朝向與實測速度才是這一圈的值
     */
    public void update(double xIn, double yIn, double turnIn, boolean fieldRelative, double headingRad,
                       double velXMps, double velYMps, double velOmegaRadPerSec) {
        // 2-1 這一圈的時間
        long now = SwerveModule.nanoClock.getAsLong();
        lastDtSec = (now - lastLoopNanos) / 1e9;
        lastLoopNanos = now;
        calculate(xIn, yIn, turnIn, fieldRelative, headingRad,
                velXMps, velYMps, velOmegaRadPerSec, lastDtSec);
    }

    /** 給 swerve.drive() 邊轉邊走補償用的 dt (s) */
    public double getControlDtSec() {
        return SwerveMath.clampDtSec(lastDtSec);
    }

    /** 算底盤速度 */
    public void calculate(double xIn, double yIn, double turnIn, boolean fieldRelative, double headingRad,
                          double velXMps, double velYMps, double velOmegaRadPerSec, double dtSec) {
        // 2-2 死區
        deadbandX = applyDeadband(xIn);
        deadbandY = applyDeadband(yIn);
        deadbandTurn = applyDeadband(turnIn);

        // 2-3 搖桿 → 目標速度：× 最高速度 × 速度百分比
        double maxMps = kFullStickMps * (driveSpeedPercent / 100.0)
                / Math.max(1.0, Math.hypot(deadbandX, deadbandY));
        double stickX = deadbandX * maxMps;
        double stickY = deadbandY * maxMps;

        // 2-4 平移平順限制：目標與實測速度要在同一個座標
        double lastVxMps = vxMps, lastVyMps = vyMps;
        if (fieldRelative) {
            // 2-4-1 Field-centric：搖桿向量轉 +駕駛視角，變成場地座標
            limitTranslation(stickX * driverForwardCos - stickY * driverForwardSin,
                    stickX * driverForwardSin + stickY * driverForwardCos,
                    velXMps, velYMps, SwerveMath.clampDtSec(dtSec));
        } else {
            // 2-4-2 Robot-centric：搖桿就是車身座標，實測速度轉成車身座標
            double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
            limitTranslation(stickX, stickY,
                    velXMps * cos + velYMps * sin, -velXMps * sin + velYMps * cos,
                    SwerveMath.clampDtSec(dtSec));
        }

        limitDecel(lastVxMps, lastVyMps, Math.hypot(velXMps, velYMps), SwerveMath.clampDtSec(dtSec));

        // 2-5 旋轉：heading hold→ 反打保護
        double omega = deadbandTurn * kFullStickMps / DriveConstants.kDriveBaseRadiusMeters
                * (turnSpeedPercent / 100.0);
        // 2-5-1 邊走邊轉：先替平移留一部分輪速（kTurnReserve），剩下的才給旋轉
        double spareMps = kFullStickMps - kTurnReserve * Math.hypot(stickX, stickY);
        double maxOmega = spareMps / DriveConstants.kDriveBaseRadiusMeters;
        omega = SwerveMath.clamp(omega, -maxOmega, maxOmega);
        omega = applyHeadingHold(omega, deadbandTurn == 0.0, headingRad, velOmegaRadPerSec, dtSec);
        // ! holdScale 每圈都要呼叫（會記住停穩了沒），不能只在鎖車頭時才呼叫
        double holdScale = holdScale(Math.hypot(stickX, stickY), Math.hypot(velXMps, velYMps));
        if (holdingHeading) omega *= holdScale;
        omegaRadPerSec = limitTurnReversal(omega, velOmegaRadPerSec);
    }

    /**
     * 設定搖桿「往前」對應的場地方向 (rad)
     * ! 設定之後要呼叫 reset()，不然車子會先往舊方向衝一下
     */
    public void setDriverForward(double headingRad) {
        driverForwardCos = Math.cos(headingRad);
        driverForwardSin = Math.sin(headingRad);
    }

    /** 平順限制歸零、清掉 heading hold 目標、loop 計時重新開始 */
    public void reset() {
        lastLoopNanos = SwerveModule.nanoClock.getAsLong();
        refXMps = 0.0;
        refYMps = 0.0;
        vxMps = 0.0;
        vyMps = 0.0;
        driving = false;
        pathActive = false;
        resetHeadingHold();
    }

    // =====================================================================
    // 3. 速度百分比（dpad 調速）
    // =====================================================================

    /** 平移速度百分比 ± delta（限制在 kSpeedMinPercent ~ kSpeedMaxPercent） */
    public void changeDriveSpeedPercent(double deltaPercent) {
        driveSpeedPercent = clampSpeedPercent(driveSpeedPercent + deltaPercent);
    }

    /** 旋轉速度百分比 ± delta */
    public void changeTurnSpeedPercent(double deltaPercent) {
        turnSpeedPercent = clampSpeedPercent(turnSpeedPercent + deltaPercent);
    }

    public double getDriveSpeedPercent() {
        return driveSpeedPercent;
    }

    public double getTurnSpeedPercent() {
        return turnSpeedPercent;
    }

    // =====================================================================
    // 4. Heading hold
    // =====================================================================

    /** 開 / 關 heading hold（B 鍵） */
    public void toggleHeadingHold() {
        headingHoldEnabled = !headingHoldEnabled;
        resetHeadingHold();
    }

    /**
     * 清掉目前鎖住的方向，等下一次放開搖桿時重新抓目標
     * ! 重設朝向（resetDriverForward / resetOdometry）之後一定要呼叫，
     * ! 否則舊目標是舊座標系的角度，車子會突然轉向
     */
    public void resetHeadingHold() {
        holdingHeading = false;
        releaseJustReset = true;
    }

    /**
     * 立刻鎖住指定方向，跳過放開搖桿後的等待
     * ! 旋轉搖桿要在死區內，否則下一圈會把鎖定取消
     */
    public void holdHeadingAt(double targetRad) {
        headingHoldEnabled = true;
        holdingHeading = true;
        holdTargetRad = SwerveMath.angleWrapRad(targetRad);
    }

    /** true = heading hold 已開啟 */
    public boolean isHeadingHoldEnabled() {
        return headingHoldEnabled;
    }

    /** true = 正在鎖方向（不是等待中） */
    public boolean isHoldingHeading() {
        return holdingHeading;
    }

    /** 鎖住的目標方向 (rad) */
    public double getHoldTargetRad() {
        return holdTargetRad;
    }

    // =====================================================================
    // 5. 內部計算
    // =====================================================================

    /** 平移平順限制，結果寫進 vxMps / vyMps */
    private void limitTranslation(double targetX, double targetY, double velX, double velY, double dtSec) {
        // 5-1 放開搖桿 → 立刻歸零（BRAKE）
        if (targetX == 0.0 && targetY == 0.0) {
            refXMps = refYMps = vxMps = vyMps = 0.0;   // 實際的收速在 limitDecel
            driving = false;
            return;
        }

        // 5-2 剛開始推搖桿：從目前真正的速度接續
        if (!driving) {
            driving = true;
            refXMps = velX;
            refYMps = velY;
        }

        // 5-3 R 離實際速度太遠→ 拉回來一點，避免高速時直接逆轉馬達
        // ! 其他情況要拉得比前進慢（kMaxPullMps2 < maxAccelMps2），R 才一定會走到搖桿的方向；
        // ! 否則被對手推著走、輪子零點歪、Pinpoint 方向填反時，R 會被帶走，車子變慢或越開越偏
        double leadX = refXMps - velX;
        double leadY = refYMps - velY;
        double lead = Math.hypot(leadX, leadY);
        if (lead > kMaxRefLeadMps) {
            double pastStickMps = (leadX * (refXMps - targetX) + leadY * (refYMps - targetY)) / lead;
            double pullMps = Math.min(lead - kMaxRefLeadMps, Math.max(pastStickMps, kMaxPullMps2 * dtSec));
            refXMps -= leadX / lead * pullMps;
            refYMps -= leadY / lead * pullMps;
        }

        // 5-4 R 往目標走一步，每秒最多 maxAccelMps2
        double gapX = targetX - refXMps;
        double gapY = targetY - refYMps;
        double gap = Math.hypot(gapX, gapY);
        double stepMps = Math.min(gap, maxAccelMps2 * dtSec);
        double stepX = gap < 1e-9 ? 0.0 : gapX / gap * stepMps;
        double stepY = gap < 1e-9 ? 0.0 : gapY / gap * stepMps;
        refXMps += stepX;
        refYMps += stepY;

        // 5-5 輪子方向 = 搖桿方向
        double targetMps = Math.hypot(targetX, targetY);
        double dirX = targetX / targetMps;
        double dirY = targetY / targetMps;
        double alongMps = refXMps * dirX + refYMps * dirY;           // 負的 = 還在往反方向跑
        double accelMps2 = dtSec > 0.0 ? Math.max(0.0, stepX * dirX + stepY * dirY) / dtSec : 0.0;
        double leadMps = accelMps2 * OIConstants.kDriveLagSec;
        double speedMps = Math.max(kMinAimMps, Math.min(alongMps + leadMps, Math.max(alongMps, targetMps)));
        vxMps = dirX * speedMps;
        vyMps = dirY * speedMps;
    }

    /**
     * 限制煞車與急轉的力道：會吃掉目前動量的改變（放開、反向、轉彎），每秒最多 maxDecelMps2
     * * 純加速不受限；Pinpoint 讀不到時車速是 0，等於不限制（放開就停）
     */
    private void limitDecel(double lastX, double lastY, double speedMps, double dtSec) {
        // ! 起點不超過實際車速，頂著牆放開時才不會繼續推
        double last = Math.hypot(lastX, lastY);
        if (last > speedMps) {
            double scale = speedMps / last;
            lastX *= scale;
            lastY *= scale;
        }
        double changeX = vxMps - lastX, changeY = vyMps - lastY;
        double change = Math.hypot(changeX, changeY);
        double maxStep = maxDecelMps2 * dtSec;
        if (change <= maxStep || changeX * lastX + changeY * lastY >= 0.0) return;
        vxMps = lastX + changeX / change * maxStep;
        vyMps = lastY + changeY / change * maxStep;
        if (Math.hypot(vxMps, vyMps) < kMinAimMps) vxMps = vyMps = 0.0;
    }

    /** 旋轉反打保護：車子還在往反方向轉時，轉太快先輸出 0（煞車），慢下來才逐漸反推 */
    private static double limitTurnReversal(double omegaRadPerSec, double velOmegaRadPerSec) {
        if (omegaRadPerSec * velOmegaRadPerSec >= 0.0) return omegaRadPerSec;
        double allowed = Math.max(0.0, OIConstants.kTeleMaxReverseLeadRadPerSec - Math.abs(velOmegaRadPerSec));
        return Math.signum(omegaRadPerSec) * Math.min(Math.abs(omegaRadPerSec), allowed);
    }

    /** Heading hold：依搖桿狀態決定旋轉速度 */
    private double applyHeadingHold(double omegaRadPerSec, boolean turnStickReleased,
                                    double headingRad, double velOmegaRadPerSec, double dtSec) {
        // 5-6 放開計時：剛 reset 的那一圈從 0 開始，其餘每圈累加
        releaseSec = releaseJustReset ? 0.0 : releaseSec + dtSec;
        releaseJustReset = false;

        // 5-7 關閉，或駕駛正在轉：不鎖，照搖桿輸出
        if (!headingHoldEnabled || !turnStickReleased) {
            holdingHeading = false;
            holdTargetRad = headingRad;
            releaseSec = 0.0;
            wasSlow = false;
            return omegaRadPerSec;
        }

        // 5-8 剛放開：等車子轉得夠慢才鎖，期間目標一直跟著目前朝向
        if (!holdingHeading) {
            holdTargetRad = headingRad;
            boolean slowEnough = Math.abs(velOmegaRadPerSec) < OIConstants.kHeadingHoldEngageRadPerSec;
            boolean stopped = slowEnough && wasSlow;
            wasSlow = slowEnough;
            if (!stopped && releaseSec < OIConstants.kHeadingHoldMaxWaitSec) return omegaRadPerSec;
            holdingHeading = true;
        }

        // 5-9 鎖住：P 控制
        double errorRad = SwerveMath.angleWrapRad(holdTargetRad - headingRad);
        if (Math.abs(errorRad) < OIConstants.kHeadingHoldToleranceRad) return 0.0;
        // ! 出死區後慢慢加到全力（容許誤差的 2 倍時）：一出死區就全力的話，低速時輪子會來回抖
        errorRad *= Math.min(1.0, Math.abs(errorRad) / OIConstants.kHeadingHoldToleranceRad - 1.0);
        double maxOmega = OIConstants.kHeadingHoldMaxAngularSpeedRadiansPerSecond;
        return Math.max(-maxOmega, Math.min(maxOmega, headingHoldKp * errorRad));
    }

    /**
     * 鎖車頭的修正要保留多少（0 ~ 1）：煞車時先專心煞車，車速穩了才修車頭
     * ! 煞車期間平移命令很小，不縮小修正的話，車頭只歪 2° 輪子就會跑去擺旋轉的方向，
     * ! 四輪各自翻面，車頭反而被甩 20° ~ 40°
     */
    private double holdScale(double stickMps, double velMps) {
        // 5-10 推著搖桿：跟平移命令同比例
        if (stickMps > 0.0) {
            releasedScale = 0.0;
            return Math.min(1.0, Math.hypot(vxMps, vyMps) / stickMps);
        }
        // 5-11 放開搖桿：車速低於 kHoldAfterBrakeMps 才逐漸恢復
        releasedScale = Math.max(releasedScale, 1.0 - velMps / kHoldAfterBrakeMps);
        return releasedScale;
    }

    /** 絕對值小於死區就當作 0 */
    private static double applyDeadband(double value) {
        return Math.abs(value) > OIConstants.kDeadband ? value : 0.0;
    }

    /** 速度百分比限制在最低 ~ 最高之間 */
    private static double clampSpeedPercent(double percent) {
        return Math.max(OIConstants.kSpeedMinPercent, Math.min(OIConstants.kSpeedMaxPercent, percent));
    }

    // =====================================================================
    // 6. 路線修正
    // =====================================================================

    /**
     * 搖桿即時畫路線：車子被帶偏時，走回離目前最近的那一點，同時繼續往前
     * ! 只能修「輪子歪、打滑、被推」造成的偏；Pinpoint 的車頭方向自己歪掉時，路線也會跟著歪
     * ! 要在 update() 之後、swerve.drive() 之前呼叫，而且只能用在場地視角、Pinpoint 正常的時候
     */
    public void correctPath(double xMeters, double yMeters, double velXMps, double velYMps) {
        // 6-1 放開搖桿 → 沒有路線
        if (!driving) {
            pathActive = false;
            return;
        }
        double speedMps = Math.hypot(vxMps, vyMps);   // ! driving 時至少是 kMinAimMps，不會除以 0
        double dirX = vxMps / speedMps, dirY = vyMps / speedMps;

        // 6-2 剛開始推，或搖桿轉了方向 → 新路線
        if (!pathActive || dirX * pathDirX + dirY * pathDirY < Math.cos(kPathNewStickRad)) {
            if (!pathActive) {
                pathLastX = xMeters;
                pathLastY = yMeters;
            }
            pathActive = true;
            pathWaitSec = kPathMaxSettleSec;
            pathDirX = dirX;
            pathDirY = dirY;
        }

        // 6-3 這一圈往旁邊（搖桿方向的左邊）移動多少
        double leftMeters = -(xMeters - pathLastX) * dirY + (yMeters - pathLastY) * dirX;
        double leftMps = -velXMps * dirY + velYMps * dirX;
        pathLastX = xMeters;
        pathLastY = yMeters;

        // 6-4 還在側滑：先不記，路線從側滑停下來的地方開始
        if (pathWaitSec > 0.0) {
            pathWaitSec -= getControlDtSec();
            pathOffMeters = 0.0;
            if (Math.abs(leftMps) > kPathSettledMps) return;
            pathWaitSec = 0.0;
        }

        // 6-5 偏太多 → 放棄這條
        pathOffMeters += leftMeters;
        if (Math.abs(pathOffMeters) > kPathGiveUpMeters) {
            pathWaitSec = Double.POSITIVE_INFINITY;
            return;
        }

        // 6-6 把行進方向往路線轉，速度大小不變
        double turnRad = SwerveMath.clamp(Math.atan2(-kPathP * pathOffMeters, Math.max(speedMps, kPathMinMps)),
                -kPathMaxTurnRad, kPathMaxTurnRad);
        double cos = Math.cos(turnRad), sin = Math.sin(turnRad);
        vxMps = speedMps * (dirX * cos - dirY * sin);
        vyMps = speedMps * (dirX * sin + dirY * cos);
    }

    /** 暫停路線修正：駕駛關掉、Pinpoint 斷線、車頭視角時每圈呼叫，恢復時才會從當下的位置重新開始 */
    public void resetPath() {
        pathActive = false;
    }
}
