package org.firstinspires.ftc.teamcode.Swerve;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.util.MathUtils;
import org.firstinspires.ftc.teamcode.Swerve.auto.AutoMath;

/**
 * 搖桿駕駛：搖桿 → 底盤速度（不依賴 FTC SDK）
 *
 * 誰在用（同一份計算，模擬結果就是實車結果）：
 *   - Swerve_TeleOp、PidfLiveTuner（實車）：update() 自己量 dt，
 *     再由呼叫端寫 swerve.drive(vxMps, vyMps, omegaRadPerSec, fieldRelative, getControlDtSec())
 *   - DesktopSim：calculate()，dt 由模擬器傳入
 *   ! 不可引用 SwerveModule / SwerveSubsystem（依賴 android），DesktopSim 會編譯不過，
 *   ! 所以 swerve.drive(...) 留在呼叫端（見 Swerve_TeleOp 2-3）
 *
 * 每圈流程（calculate）：
 *   死區 → 平移只限起步加速 → × 最高速度 × dpad 百分比 → heading hold → field-centric 轉駕駛視角
 *
 * 平移加速度限制（只限「加速」，煞車與換方向立刻生效）：
 *   - 向量長度先限制在 1（手把斜推會超過 1）
 *   - 方向：每圈直接用搖桿的方向（即刻轉彎）
 *   - 長度變小（放開、收油）：立刻變成搖桿值（即刻停車）
 *   - 長度變大：從「目前速度在新方向上的分量」開始，每秒最多加 kTeleDriveMaxAccelerationUnitsPerSecond
 *     反向 / 轉 90° 時分量 = 0，先停再從 0 加速，不會帶著舊速度側滑
 *   - 旋轉不限制：搖桿推多少就轉多快
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 每圈計算
 *   3. 速度百分比（dpad 調速）
 *   4. Heading hold
 *   5. 內部計算
 */
public final class JoystickDrive {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 駕駛視角（deg → rad 已在 Constants 換算）
    private static final double kDriverForwardCos = Math.cos(TeleOpStartConstants.kDriverForwardHeadingRad);
    private static final double kDriverForwardSin = Math.sin(TeleOpStartConstants.kDriverForwardHeadingRad);

    // 1-2 輸出：送給 SwerveSubsystem.drive() 的速度（fieldRelative 時是場地座標）
    public double vxMps, vyMps, omegaRadPerSec;

    // 1-3 中間值（DesktopSim 畫面顯示用）
    public double deadbandX, deadbandY, deadbandTurn;   // 死區後（-1 ~ 1）
    public double limitedX, limitedY;                   // 加速度限制後（-1 ~ 1）

    // 1-4 速度百分比（全速 = 100%）
    private double driveSpeedPercent = OIConstants.kDriveSpeedStartPercent;
    private double turnSpeedPercent = OIConstants.kTurnSpeedStartPercent;

    // 1-5 Heading hold 狀態
    // 只有 kP 可在執行中調（PidfLiveTuner）；最大角速度、容許誤差、延遲鎖死在 OIConstants
    public double headingHoldKp = OIConstants.kHeadingHoldP;   // 單位 (rad/s) / rad
    private boolean headingHoldEnabled = OIConstants.kHeadingHoldEnabledDefault;
    private boolean holdingHeading = false;    // true = 正在鎖方向
    private double holdTargetRad = 0.0;        // 單位 rad：要鎖住的車頭方向
    private double releaseSec = 0.0;           // 單位 s：放開旋轉搖桿後經過的時間
    private boolean releaseJustReset = true;   // true = 剛呼叫 resetHeadingHold()，下一圈計時從 0 開始

    // 1-6 Loop 計時（update() 用；System.nanoTime 是純 Java，DesktopSim 也能編譯）
    private long lastLoopNanos = System.nanoTime();
    private double lastDtSec = 0.0;            // 單位 s：上一圈的 dt（未 clamp）

    // =====================================================================
    // 2. 每圈計算
    // =====================================================================

    /**
     * 實車每圈呼叫：量這一圈的 dt，再算底盤速度（結果在 vxMps / vyMps / omegaRadPerSec）
     * ! 一般 OpMode 要先呼叫 swerve.periodic()，headingRad 才是這一圈的值
     */
    public void update(double xIn, double yIn, double turnIn, boolean fieldRelative, double headingRad) {
        // 2-1 這一圈的時間（上一次 update / reset → 這一次）
        long now = System.nanoTime();
        lastDtSec = (now - lastLoopNanos) / 1e9;
        lastLoopNanos = now;
        calculate(xIn, yIn, turnIn, fieldRelative, headingRad, lastDtSec);
    }

    /**
     * 給 swerve.drive() 邊轉邊走補償用的 dt (s)
     * 跟 Auto 一樣 clamp 到 kMaxControlDtSec，避免第一圈或卡頓的一圈補償過頭
     * ! 只補償 loop 的延遲，補不到 CRServo 轉向的延遲，所以邊轉邊走仍可能微偏
     */
    public double getControlDtSec() {
        return AutoMath.clampDtSec(lastDtSec);
    }

    /** 上一圈的 loop 時間 (ms) */
    public double getLoopMs() {
        return lastDtSec * 1000.0;
    }

    /**
     * 算底盤速度（dt 由呼叫端給；DesktopSim 用這個）
     *
     * @param xIn           往前輸入 (-1 ~ 1)
     * @param yIn           往左輸入 (-1 ~ 1)
     * @param turnIn        逆時針旋轉輸入 (-1 ~ 1)
     * @param fieldRelative true = 以場地為準（field-centric）
     * @param headingRad    目前車頭朝向 (rad)，heading hold 用
     * @param dtSec         距離上一圈的時間 (s)，未 clamp
     */
    public void calculate(double xIn, double yIn, double turnIn, boolean fieldRelative,
                          double headingRad, double dtSec) {
        // 2-2 死區
        deadbandX = applyDeadband(xIn);
        deadbandY = applyDeadband(yIn);
        deadbandTurn = applyDeadband(turnIn);

        // 2-3 平移只限起步加速（向量長度先限制在 1：手把斜推會超過 1，低速檔斜走會比直走快）
        limitTranslation(deadbandX, deadbandY, dtSec);

        // 2-4 × 最高速度 × 速度百分比（百分比乘在限制器之後：dpad 調速立刻生效）
        double driveScale = driveSpeedPercent / 100.0;
        double vx = limitedX * DriveConstants.kPhysicalMaxSpeedMetersPerSecond * driveScale;
        double vy = limitedY * DriveConstants.kPhysicalMaxSpeedMetersPerSecond * driveScale;
        double omega = deadbandTurn * DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond
                * (turnSpeedPercent / 100.0);

        // 2-5 Heading hold：旋轉搖桿在死區內 → 自動修正車頭方向
        omegaRadPerSec = applyHeadingHold(omega, deadbandTurn == 0.0, headingRad, dtSec);

        // 2-6 Field-centric：搖桿向量轉 +駕駛視角，變成場地座標（robot-centric 不轉）
        // * 例：駕駛視角 90° 時，搖桿往前 (1, 0) → 場地 +y (0, 1)
        if (fieldRelative) {
            vxMps = vx * kDriverForwardCos - vy * kDriverForwardSin;
            vyMps = vx * kDriverForwardSin + vy * kDriverForwardCos;
        } else {
            vxMps = vx;
            vyMps = vy;
        }
    }

    /** 開始駕駛時呼叫：加速度限制器歸零、清掉 heading hold 目標、loop 計時重新開始 */
    public void reset() {
        lastLoopNanos = System.nanoTime();
        limitedX = 0.0;
        limitedY = 0.0;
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
     * 立刻鎖住指定方向，跳過放開搖桿後的等待（PidfLiveTuner 的目標步階測試用）
     * ! 旋轉搖桿要在死區內，否則下一圈會把鎖定取消
     */
    public void holdHeadingAt(double targetRad) {
        headingHoldEnabled = true;
        holdingHeading = true;
        holdTargetRad = MathUtils.normalizeRadians(targetRad, false);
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

    /** 平移加速度限制：減速 / 換方向立刻到位，加速每圈最多 kTeleDriveMaxAccelerationUnitsPerSecond × dt */
    private void limitTranslation(double targetX, double targetY, double dtSec) {
        // 5-1 放開搖桿 → 立刻歸零
        double hypot = Math.hypot(targetX, targetY);
        if (hypot < 1e-9) {
            limitedX = 0.0;
            limitedY = 0.0;
            return;
        }

        // 5-2 方向直接用搖桿方向；長度 = min(搖桿長度（最多 1）, 目前速度在新方向的分量 + 這圈可加的量)
        // * 分量用 max(0, ·)：反向時不能帶著舊速度往回衝，先停再加速
        double ux = targetX / hypot;
        double uy = targetY / hypot;
        double maxStep = OIConstants.kTeleDriveMaxAccelerationUnitsPerSecond * Math.max(0.0, dtSec);
        double carriedMag = Math.max(0.0, limitedX * ux + limitedY * uy);
        double mag = Math.min(Math.min(hypot, 1.0), carriedMag + maxStep);
        limitedX = ux * mag;
        limitedY = uy * mag;
    }

    /**
     * Heading hold：依搖桿狀態決定旋轉速度
     *
     * @param omegaRadPerSec    搖桿算出來的旋轉速度 (rad/s)
     * @param turnStickReleased true = 旋轉搖桿在死區內
     * @param headingRad        目前車頭朝向 (rad)
     * @param dtSec             這一圈的時間 (s)
     * @return 送給底盤的旋轉速度 (rad/s)
     */
    private double applyHeadingHold(double omegaRadPerSec, boolean turnStickReleased,
                                    double headingRad, double dtSec) {
        // 5-3 放開計時：剛 reset 的那一圈從 0 開始，其餘每圈累加
        releaseSec = releaseJustReset ? 0.0 : releaseSec + dtSec;
        releaseJustReset = false;

        // 5-4 關閉，或駕駛正在轉：不鎖，照搖桿輸出
        if (!headingHoldEnabled || !turnStickReleased) {
            holdingHeading = false;
            holdTargetRad = headingRad;
            releaseSec = 0.0;
            return omegaRadPerSec;
        }

        // 5-5 剛放開：等延遲時間，期間目標一直跟著目前朝向（車子靠慣性多轉的角度會被接受）
        if (!holdingHeading) {
            holdTargetRad = headingRad;
            if (releaseSec < OIConstants.kHeadingHoldDelaySec) return omegaRadPerSec;
            holdingHeading = true;
        }

        // 5-6 鎖住：P 控制（誤差 > 0 代表要逆時針轉）；誤差很小就不修正，避免停著時輪子來回抖
        double errorRad = MathUtils.normalizeRadians(holdTargetRad - headingRad, false);
        if (Math.abs(errorRad) < OIConstants.kHeadingHoldToleranceRad) return 0.0;
        double maxOmega = OIConstants.kHeadingHoldMaxAngularSpeedRadiansPerSecond;
        return Math.max(-maxOmega, Math.min(maxOmega, headingHoldKp * errorRad));
    }

    /** 絕對值小於死區就當作 0 */
    private static double applyDeadband(double value) {
        return Math.abs(value) > OIConstants.kDeadband ? value : 0.0;
    }

    /** 速度百分比限制在最低 ~ 最高之間 */
    private static double clampSpeedPercent(double percent) {
        return Math.max(OIConstants.kSpeedMinPercent, Math.min(OIConstants.kSpeedMaxPercent, percent));
    }
}
