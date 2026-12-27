package org.firstinspires.ftc.teamcode.Swerve.core.teleop;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;

/**
 * 搖桿駕駛：搖桿 → 底盤速度
 *
 * 誰在用（同一份計算，模擬結果就是實車結果）：Swerve_TeleOp、調參網頁（core/tuning/）、DesktopSim
 *   update() 自己量 dt，再由呼叫端寫
 *   swerve.drive(vxMps, vyMps, omegaRadPerSec, fieldRelative, getControlDtSec())
 *
 * 每圈流程（calculate）：
 *   死區 → 搖桿換成目標速度（駕駛視角）→ 平順限制 → 邊走邊轉限制 → heading hold → 旋轉反打保護
 *
 * 平移平順限制（limitTranslation）：
 *   輪子方向：直接對準搖桿，不等車速（跟 19153 一樣），換方向才不會覺得輪子慢半拍
 *   輪子速度：參考速度 R 每圈往目標速度移動一小步，每秒最多 kTeleMaxAccelMps2；取 R 在搖桿方向的分量
 *     - 放開搖桿：不經過 R，立刻輸出 0（煞車）
 *     - 換方向：輪子馬上轉過去，用輪胎側面把舊方向的速度煞掉，新方向的馬力跟著 R 慢慢加
 *     - 反向：高速時幾乎只煞車，車速降下來後反向馬力才慢慢加大，不會在高速時直接逆轉馬達
 *     - 加速時多給「加速度 × kDriveLagSec」，抵銷馬達反應慢
 *   * R 會被拉在實際速度（Pinpoint）附近，但拉回比前進慢，所以最後一定會走到搖桿要的方向與速度
 *   * 放開再推時，從目前真正的速度接續
 *   * 收一半油門時的減速由 SwerveModule 的收油煞車負責
 *
 * 旋轉：原地轉時搖桿推多少就轉多快；反打時先煞車再反推（四顆馬達同時逆轉會把電壓拉垮）
 *   邊走邊轉時走路優先：平移推得越多，旋轉的上限越低（全推約 4 rad/s）
 *   邊轉邊換方向時，煞車期間輪子會先照旋轉的方向擺：往自轉那一側會慢約 0.1 ~ 0.25 s，往斜後方慢約 0.08 s
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 每圈計算
 *   3. 速度百分比（dpad 調速）
 *   4. Heading hold
 *   5. 內部計算
 *   6. 路線修正（只有 Swerve_PathTeleOp 用）
 */
public final class JoystickDrive {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 駕駛視角：搖桿往前對應的場地方向（用 setDriverForward() 改）
    private double driverForwardCos = Math.cos(TeleOpStartConstants.kDriverForwardHeadingRad);
    private double driverForwardSin = Math.sin(TeleOpStartConstants.kDriverForwardHeadingRad);

    // 1-2 輸出：送給 SwerveSubsystem.drive() 的速度（fieldRelative 時是場地座標）
    public double vxMps, vyMps, omegaRadPerSec;

    // 1-3 中間值（DesktopSim 畫面顯示用）
    public double deadbandX, deadbandY, deadbandTurn;   // 死區後（-1 ~ 1）

    // 1-3-1 平順限制的參考速度 R（單位 m/s，座標跟輸出一樣）
    private static final double kMaxRefLeadMps = 0.3;   // 單位 m/s：R 最多離實際速度這麼遠（鎖死，不調）
    private static final double kMaxPullMps2 = 2.5;     // 單位 m/s²：R 被拉回的速度上限（鎖死，不調）
    // 邊走邊轉時，全推平移要留多少輪速給它（鎖死，不調）：越大走得越快、轉得越慢。兩桿全推時約 1.3 m/s、4 rad/s
    private static final double kTurnReserve = 0.48;
    private static final double kMinAimMps = 0.02;      // 單位 m/s：煞車期間的最低速度命令（鎖死，不調）
    // ! kMinAimMps 要大於 kMinDriveSpeedMps，不然模組會當成停車，輪子就不轉了
    public double refXMps, refYMps;
    private boolean driving = false;                    // true = 平移搖桿正在推

    // 1-4 速度百分比（全速 = 100%）
    private double driveSpeedPercent = OIConstants.kDriveSpeedStartPercent;
    private double turnSpeedPercent = OIConstants.kTurnSpeedStartPercent;

    // 1-5 Heading hold 狀態
    // 只有 kP 可在執行中調（調參網頁）；最大角速度、容許誤差、鎖定條件鎖死在 OIConstants
    public double headingHoldKp = OIConstants.kHeadingHoldP;   // 單位 (rad/s) / rad
    private boolean headingHoldEnabled = OIConstants.kHeadingHoldEnabledDefault;
    private boolean holdingHeading = false;    // true = 正在鎖方向
    private double holdTargetRad = 0.0;        // 單位 rad：要鎖住的車頭方向
    private double releaseSec = 0.0;           // 單位 s：放開旋轉搖桿後經過的時間
    private static final double kHoldAfterBrakeMps = 0.5;   // 單位 m/s：放開平移後，車速低於這個才開始修車頭（鎖死，不調）
    private double releasedScale = 0.0;        // 放開平移後，修正恢復到多少（0 ~ 1）
    private boolean wasSlow = false;           // true = 上一圈就已經轉得夠慢
    private boolean releaseJustReset = true;   // true = 剛呼叫 resetHeadingHold()，下一圈計時從 0 開始

    // 1-6 Loop 計時（update() 用；時鐘跟 SwerveModule 共用，DesktopSim 會換成模擬時間）
    private long lastLoopNanos = SwerveModule.nanoClock.getAsLong();
    private double lastDtSec = 0.0;            // 單位 s：上一圈的 dt（未 clamp）

    // 1-7 路線修正（鎖死，不調；公式見第 6 區）
    private static final double kPathP = 4.0;                                // 單位 (m/s) / m
    private static final double kPathMaxTurnRad = Math.toRadians(20.0);      // 單位 rad：最多把行進方向轉這麼多
    private static final double kPathGiveUpMeters = 0.20;                    // 單位 m：偏超過這麼多就放棄舊路線
    private static final double kPathNewStickRad = Math.toRadians(10.0);     // 單位 rad：搖桿轉超過這麼多 = 新路線
    private static final double kPathSettledMps = 0.15;                      // 單位 m/s：側滑比這慢，新路線才開始
    private static final double kPathMaxSettleSec = 0.6;                     // 單位 s：換方向後最多等這麼久
    private static final double kPathMinMps = 0.3;                           // 單位 m/s：剛起步時不要轉太大
    private boolean pathActive = false;        // true = 正在走一條路線
    private double pathOffMeters = 0.0;        // 單位 m：離路線多遠，偏左為正
    private double pathWaitSec = 0.0;          // 單位 s：> 0 = 還在等側滑停下來，先不修正
    private double pathDirX, pathDirY;         // 這條路線開始時的搖桿方向（單位向量）
    private double pathLastX, pathLastY;       // 單位 m：上一圈的位置

    // =====================================================================
    // 2. 每圈計算
    // =====================================================================

    /**
     * 實車每圈呼叫：量這一圈的 dt，再算底盤速度（結果在 vxMps / vyMps / omegaRadPerSec）
     * ! 一般 OpMode 要先呼叫 swerve.periodic()，朝向與實測速度才是這一圈的值
     */
    public void update(double xIn, double yIn, double turnIn, boolean fieldRelative, double headingRad,
                       double velXMps, double velYMps, double velOmegaRadPerSec) {
        // 2-1 這一圈的時間（上一次 update / reset → 這一次）
        long now = SwerveModule.nanoClock.getAsLong();
        lastDtSec = (now - lastLoopNanos) / 1e9;
        lastLoopNanos = now;
        calculate(xIn, yIn, turnIn, fieldRelative, headingRad,
                velXMps, velYMps, velOmegaRadPerSec, lastDtSec);
    }

    /**
     * 給 swerve.drive() 邊轉邊走補償用的 dt (s)
     * 跟 Auto 一樣 clamp 到 kMaxControlDtSec，避免第一圈或卡頓的一圈補償過頭
     * * 這裡只管 loop 的延遲；轉向伺服的延遲由 TurnController 的目標轉速前饋處理
     */
    public double getControlDtSec() {
        return SwerveMath.clampDtSec(lastDtSec);
    }

    /**
     * 算底盤速度（update() 量好這一圈的時間後呼叫）
     *
     * @param xIn           往前輸入 (-1 ~ 1)
     * @param yIn           往左輸入 (-1 ~ 1)
     * @param turnIn        逆時針旋轉輸入 (-1 ~ 1)
     * @param fieldRelative true = 以場地為準（field-centric）
     * @param headingRad    目前車頭朝向 (rad)
     * @param velXMps       實測速度，場地座標 +x (m/s)；讀不到就傳 0
     * @param velYMps       實測速度，場地座標 +y (m/s)
     * @param velOmegaRadPerSec 實測角速度 (rad/s)
     * @param dtSec         距離上一圈的時間 (s)，未 clamp
     */
    public void calculate(double xIn, double yIn, double turnIn, boolean fieldRelative, double headingRad,
                          double velXMps, double velYMps, double velOmegaRadPerSec, double dtSec) {
        // 2-2 死區
        deadbandX = applyDeadband(xIn);
        deadbandY = applyDeadband(yIn);
        deadbandTurn = applyDeadband(turnIn);

        // 2-3 搖桿 → 目標速度：× 最高速度 × 速度百分比
        // * 向量長度先限制在 1：手把斜推會超過 1，低速檔斜走會比直走快
        double maxMps = DriveConstants.kPhysicalMaxSpeedMetersPerSecond * (driveSpeedPercent / 100.0)
                / Math.max(1.0, Math.hypot(deadbandX, deadbandY));
        double stickX = deadbandX * maxMps;
        double stickY = deadbandY * maxMps;

        // 2-4 平移平順限制：目標與實測速度要在同一個座標
        if (fieldRelative) {
            // 2-4-1 Field-centric：搖桿向量轉 +駕駛視角，變成場地座標
            // * 例：駕駛視角 90° 時，搖桿往前 (1, 0) → 場地 +y (0, 1)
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

        // 2-5 旋轉：heading hold（旋轉搖桿在死區內才自動修正）→ 反打保護
        double omega = deadbandTurn * DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond
                * (turnSpeedPercent / 100.0);
        // 2-5-1 邊走邊轉：先替平移留一部分輪速（kTurnReserve），剩下的才給旋轉
        // * 兩桿一起推時，車速 1.0 → 1.3 m/s；代價是轉得比較慢，打滑也多一點
        double spareMps = DriveConstants.kPhysicalMaxSpeedMetersPerSecond - kTurnReserve * Math.hypot(stickX, stickY);
        double maxOmega = spareMps / DriveConstants.kDriveBaseRadiusMeters;
        omega = SwerveMath.clamp(omega, -maxOmega, maxOmega);
        omega = applyHeadingHold(omega, deadbandTurn == 0.0, headingRad, velOmegaRadPerSec, dtSec);
        // ! holdScale 每圈都要呼叫（會記住停穩了沒），不能只在鎖車頭時才呼叫
        double holdScale = holdScale(Math.hypot(stickX, stickY), Math.hypot(velXMps, velYMps));
        if (holdingHeading) omega *= holdScale;
        omegaRadPerSec = limitTurnReversal(omega, velOmegaRadPerSec);
    }

    /**
     * 設定搖桿「往前」對應的場地方向 (rad)；車子的位置與朝向都不變，砲台瞄準才不會跟著歪
     * ! 設定之後要呼叫 reset()，不然車子會先往舊方向衝一下
     */
    public void setDriverForward(double headingRad) {
        driverForwardCos = Math.cos(headingRad);
        driverForwardSin = Math.sin(headingRad);
    }

    /**
     * 平順限制歸零、清掉 heading hold 目標、loop 計時重新開始
     * 呼叫時機：開始駕駛、重設駕駛視角、切換 Field-centric / Robot-centric（座標系改變）
     */
    public void reset() {
        lastLoopNanos = SwerveModule.nanoClock.getAsLong();
        refXMps = 0.0;
        refYMps = 0.0;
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

    /** 目前平移速度百分比 */
    public double getDriveSpeedPercent() {
        return driveSpeedPercent;
    }

    /** 目前旋轉速度百分比 */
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
     * 立刻鎖住指定方向，跳過放開搖桿後的等待（調參網頁的「鎖車頭」測試用）
     * ! 旋轉搖桿要在死區內，否則下一圈會把鎖定取消
     */
    public void holdHeadingAt(double targetRad) {
        headingHoldEnabled = true;
        holdingHeading = true;
        holdTargetRad = SwerveMath.angleWrapRad(targetRad);
    }

    /** true = heading hold 已開啟（可能還在等待，見 isHoldingHeading） */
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

    /**
     * 平移平順限制（公式見類別說明），結果寫進 vxMps / vyMps
     * 所有參數都是同一個座標（field-centric = 場地、robot-centric = 車身），單位 m/s
     */
    private void limitTranslation(double targetX, double targetY, double velX, double velY, double dtSec) {
        // 5-1 放開搖桿 → 立刻歸零（BRAKE）
        if (targetX == 0.0 && targetY == 0.0) {
            refXMps = refYMps = vxMps = vyMps = 0.0;
            driving = false;
            return;
        }

        // 5-2 剛開始推搖桿：從目前真正的速度接續
        if (!driving) {
            driving = true;
            refXMps = velX;
            refYMps = velY;
        }

        // 5-3 R 離實際速度太遠（超過 kMaxRefLeadMps）→ 拉回來一點，避免高速時直接逆轉馬達
        // * R 已經超過搖桿要的速度（例：頂牆後改推後退）→ 一次拉到位，反應才快
        // ! 其他情況要拉得比前進慢（kMaxPullMps2 < kTeleMaxAccelMps2），R 才一定會走到搖桿的方向；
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

        // 5-4 R 往目標走一步，每秒最多 kTeleMaxAccelMps2
        double gapX = targetX - refXMps;
        double gapY = targetY - refYMps;
        double gap = Math.hypot(gapX, gapY);
        double stepMps = Math.min(gap, OIConstants.kTeleMaxAccelMps2 * dtSec);
        double stepX = gap < 1e-9 ? 0.0 : gapX / gap * stepMps;
        double stepY = gap < 1e-9 ? 0.0 : gapY / gap * stepMps;
        refXMps += stepX;
        refYMps += stepY;

        // 5-5 輪子方向 = 搖桿方向；速度 = R 在搖桿方向的分量 + 加速提前量，但不超過搖桿要求的速度
        // * 不可以讓輪子跟著 R 轉：R 從「前」走到「左」要 0.4 s，伺服再快輪子也只能慢慢轉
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
     * 旋轉反打保護：車子還在往反方向轉時，轉太快先輸出 0（煞車），慢下來才逐漸反推
     * * 同方向（加速、收油、放開）照 2-5 算好的值，不影響手感
     */
    private static double limitTurnReversal(double omegaRadPerSec, double velOmegaRadPerSec) {
        if (omegaRadPerSec * velOmegaRadPerSec >= 0.0) return omegaRadPerSec;
        double allowed = Math.max(0.0, OIConstants.kTeleMaxReverseLeadRadPerSec - Math.abs(velOmegaRadPerSec));
        return Math.signum(omegaRadPerSec) * Math.min(Math.abs(omegaRadPerSec), allowed);
    }

    /**
     * Heading hold：依搖桿狀態決定旋轉速度
     *
     * @param omegaRadPerSec    搖桿算出來的旋轉速度 (rad/s)
     * @param turnStickReleased true = 旋轉搖桿在死區內
     * @param headingRad        目前車頭朝向 (rad)
     * @param velOmegaRadPerSec 實測角速度 (rad/s)
     * @param dtSec             這一圈的時間 (s)
     * @return 送給底盤的旋轉速度 (rad/s)
     */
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

        // 5-8 剛放開：等車子轉得夠慢才鎖，期間目標一直跟著目前朝向（車子靠慣性多轉的角度會被接受）
        if (!holdingHeading) {
            holdTargetRad = headingRad;
            boolean slowEnough = Math.abs(velOmegaRadPerSec) < OIConstants.kHeadingHoldEngageRadPerSec;
            // * 要連續兩圈都慢才鎖：只有一圈慢可能是 Pinpoint 讀到壞值，太早鎖車頭會彈回來
            boolean stopped = slowEnough && wasSlow;
            wasSlow = slowEnough;
            if (!stopped && releaseSec < OIConstants.kHeadingHoldMaxWaitSec) return omegaRadPerSec;
            holdingHeading = true;
        }

        // 5-9 鎖住：P 控制（誤差 > 0 代表要逆時針轉）；誤差很小就不修正，避免停著時輪子來回抖
        double errorRad = SwerveMath.angleWrapRad(holdTargetRad - headingRad);
        if (Math.abs(errorRad) < OIConstants.kHeadingHoldToleranceRad) return 0.0;
        double maxOmega = OIConstants.kHeadingHoldMaxAngularSpeedRadiansPerSecond;
        return Math.max(-maxOmega, Math.min(maxOmega, headingHoldKp * errorRad));
    }

    /**
     * 鎖車頭的修正要保留多少（0 ~ 1）：煞車時先專心煞車，車速穩了才修車頭
     * ! 煞車期間平移命令很小，不縮小修正的話，車頭只歪 2° 輪子就會跑去擺旋轉的方向，
     * ! 四輪各自翻面，車頭反而被甩 20° ~ 40°
     *
     * @param stickMps 搖桿要求的平移速度 (m/s)
     * @param velMps   實際車速 (m/s)
     */
    private double holdScale(double stickMps, double velMps) {
        // 5-10 推著搖桿：跟平移命令同比例
        if (stickMps > 0.0) {
            releasedScale = 0.0;
            return Math.min(1.0, Math.hypot(vxMps, vyMps) / stickMps);
        }
        // 5-11 放開搖桿：車速低於 kHoldAfterBrakeMps 才逐漸恢復
        // * 只會變大、不會變小：停穩之後再被對手推，仍然全力修正，才擋得住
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
    // 6. 路線修正（只有 Swerve_PathTeleOp 用）
    // =====================================================================

    /**
     * 搖桿即時畫路線：車子被帶偏時，走回離目前最近的那一點，同時繼續往前
     *   路線：從目前位置沿搖桿方向延伸；搖桿小幅晃動時，路線跟著彎
     *   修正：偏多少就把行進方向往回轉多少，速度大小不變（只管左右偏，不追前後進度，才不會跟駕駛搶油門）
     *   重新開始一條：搖桿轉超過 10°、偏超過 20 cm、放開搖桿
     * * 換方向時的側滑是慣性，不是飄：等側滑停下來才開始記路線，不然車子會倒回去補
     * * 偏太多就放棄：被對手推開、貼著牆滑的時候，硬要走回去只會更慢
     * ! 只能修「輪子歪、打滑、被推」造成的偏；Pinpoint 的車頭方向自己歪掉時，路線也會跟著歪
     * ! 要在 update() 之後、swerve.drive() 之前呼叫，而且只能用在場地視角、Pinpoint 正常的時候
     *
     * @param xMeters 目前位置，場地座標 (m)
     * @param yMeters 目前位置，場地座標 (m)
     * @param velXMps 實測速度，場地座標 (m/s)
     * @param velYMps 實測速度，場地座標 (m/s)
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

        // 6-5 偏太多 → 放棄這條；一直等到不再側滑（或搖桿換方向），才從那裡重新開始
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
