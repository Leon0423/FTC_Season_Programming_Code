package org.firstinspires.ftc.teamcode.subsystem;

import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;

/**
 * 一座砲台：決定要轉到幾度，再交給 ServoTurretDrive（SERVO）或 CrTurretDrive（CR）去轉
 *
 * 用法：RegisterBehavior(turret) 之後呼叫 autoAim() 或 turnTo...()；預設 OFF，不會自己轉
 *       雙砲台就 new 兩座，各給自己的 TurretConfig，共用同一個 AimTarget
 *
 * 角度：0 = 車頭正前方，逆時針為正；給人用的方法是 deg，內部一律 rad
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 命令
 *   4. 角度讀取與到位判斷
 *   5. 生命週期
 *   6. 目標角度
 *   7. 調參用（只有 CR 型）
 *   8. 內部介面 Drive
 */
public class Turret extends OpBehavior {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private enum Mode {
        OFF, AUTO_AIM, ROBOT_ANGLE, FIELD_ANGLE, OPEN_LOOP
    }

    // 1-1 換算好的常數（deg → rad 只在這裡做一次）
    private static final double kReadyToleranceRad = Math.toRadians(TurretConstants.kReadyToleranceDeg);

    // 1-2 設定與輸出
    private final AimTarget aim;
    private final TurretConfig config;
    private final Drive drive;
    private final CrTurretDrive crDrive;        // CR 型才有，跟 drive 是同一個；SERVO 型是 null

    // 1-3 目標
    private final AimTarget.Solution solution = new AimTarget.Solution();
    private Mode mode = Mode.OFF;
    private double manualRad = 0.0;             // ROBOT_ANGLE、FIELD_ANGLE 的角度
    private double manualRateRadPerSec = 0.0;   // ROBOT_ANGLE 的目標自己在動的速度
    private double openLoopPower = 0.0;         // OPEN_LOOP 的功率，正 = 逆時針
    private double targetRad = 0.0;             // 這一圈的目標（相對車頭）
    private double targetRateRadPerSec = 0.0;   // 目標自己在動的速度

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /**
     * @param aim    瞄準角度與車頭方向從這裡來；只用 turnToRobotAngle() 的話可以傳 null
     * @param config 哪一座砲台（TurretConstants 5-2）
     */
    public Turret(AimTarget aim, TurretConfig config) {
        this(aim, config, TurretConstants.kType);
    }

    /** 指定類型；只有調參與模擬器檢查用，比賽用 TurretConstants.kType */
    public Turret(AimTarget aim, TurretConfig config, TurretConstants.Type type) {
        this.aim = aim;
        this.config = config;
        crDrive = type == TurretConstants.Type.CR ? new CrTurretDrive(config) : null;
        drive = crDrive != null ? crDrive : new ServoTurretDrive(config);
    }

    // =====================================================================
    // 3. 命令
    // =====================================================================

    /** 自動瞄準 AimTarget 的目標；還沒有瞄準結果時不會動 */
    public void autoAim() {
        mode = Mode.AUTO_AIM;
    }

    /** 轉到相對車頭的角度 (deg，正前方 0，逆時針為正) */
    public void turnToRobotAngle(double angleDeg) {
        turnToRobotAngle(angleDeg, 0.0);
    }

    /** 同上，但目標自己一直在動（deg/s，逆時針為正）：用速度前饋跟上；每圈都要給新的角度 */
    public void turnToRobotAngle(double angleDeg, double rateDegPerSec) {
        mode = Mode.ROBOT_ANGLE;
        manualRad = Math.toRadians(angleDeg);
        manualRateRadPerSec = Math.toRadians(rateDegPerSec);
    }

    /** 一直指向場地的某個方向 (deg)，車子轉時會自動抵銷；需要 AimTarget */
    public void turnToFieldAngle(double angleDeg) {
        mode = Mode.FIELD_ANGLE;
        manualRad = Math.toRadians(angleDeg);
    }

    /** 停止出力（SERVO 型會停在最後的位置） */
    public void turnOff() {
        mode = Mode.OFF;
    }

    // =====================================================================
    // 4. 角度讀取與到位判斷
    // =====================================================================

    /** 目前角度 (deg)；不知道時是 NaN。! SERVO 型沒有編碼器，是用轉速推算的 */
    public double getAngleDeg() {
        return Math.toDegrees(drive.angleRad());
    }

    /** 目標角度 (deg，-180 ~ 180) */
    public double getTargetDeg() {
        return Math.toDegrees(targetRad);
    }

    /**
     * true = 已經轉到目標（誤差在 kReadyToleranceDeg 以內）；沒下命令、沒有瞄準結果時是 false
     * ! 可能一直到不了（卡住、超出範圍），等待時一定要加逾時；找不到伺服時固定回傳 true，不會讓自動卡住
     */
    public boolean isAtTarget() {
        if (!drive.isConnected()) return true;
        // * 誤差是 NaN（不知道角度）時，比較結果就是 false
        return updateTarget() && Math.abs(SwerveMath.angleWrapRad(targetRad - drive.angleRad())) <= kReadyToleranceRad;
    }

    // =====================================================================
    // 5. 生命週期
    // =====================================================================

    @Override
    public void Init() {
        if (aim != null && !aim.isRegistered()) {
            m_object.reportHardwareWarning("Turret", "AimTarget 沒有掛上，要先 RegisterBehavior(aim)");
        }
        drive.init(m_object);
    }

    @Override
    public void Start() {
        drive.start();
    }

    @Override
    public void Loop() {
        if (mode == Mode.OPEN_LOOP) {
            if (crDrive != null) crDrive.runOpenLoop(openLoopPower);
            return;
        }
        boolean hasTarget = updateTarget();
        drive.loop(hasTarget, targetRad, targetRateRadPerSec);

        if (Debug.isLogCycle() && mode != Mode.OFF && drive.isConnected()) {
            Debug.Log(config.name + (hasTarget ? String.format(" %.0f° / %.0f°", getAngleDeg(), getTargetDeg())
                    : "沒有目標：檢查 AimConstants 的目標座標與 Pinpoint"));
        }
    }

    @Override
    public void Stop() {
        mode = Mode.OFF;
        drive.stop();
    }

    // =====================================================================
    // 6. 目標角度
    // =====================================================================

    /** 更新 targetRad 與 targetRateRadPerSec；回傳 false = 現在沒有目標，不要出力 */
    private boolean updateTarget() {
        targetRateRadPerSec = 0.0;
        switch (mode) {
            case ROBOT_ANGLE:
                targetRad = SwerveMath.angleWrapRad(manualRad);
                targetRateRadPerSec = manualRateRadPerSec;
                return true;
            case FIELD_ANGLE:
                if (aim == null || !aim.hasHeading()) return false;
                targetRad = SwerveMath.angleWrapRad(manualRad - aim.getRobotHeadingRad());
                targetRateRadPerSec = -aim.getRobotOmegaRadPerSec();
                return true;
            case AUTO_AIM:
                if (aim == null || !aim.solve(config, solution)) return false;
                targetRad = solution.angleRad;
                targetRateRadPerSec = solution.rateRadPerSec;
                return true;
            default:
                return false;
        }
    }

    // =====================================================================
    // 7. 調參用（只有 CR 型；SERVO 型沒有 PID，不要呼叫）
    // =====================================================================

    /** true = CR 型，而且伺服與編碼器都找得到（有 PID 可以調） */
    public boolean canTune() {
        return crDrive != null && crDrive.canTune();
    }

    /** 直接給功率（正 = 逆時針），沒有卡住保護 */
    public void runOpenLoop(double power) {
        mode = Mode.OPEN_LOOP;
        openLoopPower = power;
    }

    /** 換增益（單位見 TurretConstants 5-4） */
    public void setGains(double kP, double kD, double kF, double kV) {
        crDrive.setGains(kP, kD, kF, kV);
    }

    /** 換零點與兩端極限（單位 deg，見 TurretConstants 5-3） */
    public void setRange(double offsetDeg, double minDeg, double maxDeg) {
        crDrive.setRange(offsetDeg, minDeg, maxDeg);
    }

    /** 忘記之前卡住幾次，重新開始算 */
    public void resetStall() {
        crDrive.resetStall();
    }

    /** 上次寫進伺服的功率，正 = 逆時針 */
    public double getPower() {
        return crDrive.getPower();
    }

    /** true = 用力推了還是不動，正在休息：卡住，或編碼器斷線 */
    public boolean isBlocked() {
        return crDrive.isBlocked();
    }

    /** 編碼器的電壓 (V)；沒有編碼器時是 NaN */
    public double getEncoderVolts() {
        return crDrive.getEncoderVolts();
    }

    /** 編碼器的原始角度 (deg，0 ~ 360)，還沒扣掉零點；沒有編碼器時是 NaN */
    public double getRawDeg() {
        return Math.toDegrees(crDrive.readRawRad());
    }

    // =====================================================================
    // 8. 內部介面 Drive：把角度變成伺服的動作
    // =====================================================================

    /** 角度一律 rad，0 = 車頭正前方，逆時針為正 */
    interface Drive {
        /** 只找硬體，不能動；找不到時用 host.reportHardwareWarning() 提醒 */
        void init(OpObject host);

        void start();

        /** 每圈呼叫；hasTarget = false 時 targetRad 不能用 */
        void loop(boolean hasTarget, double targetRad, double targetRateRadPerSec);

        void stop();

        /** true = 有硬體可以動 */
        boolean isConnected();

        /** 目前角度；不知道時是 NaN */
        double angleRad();
    }
}
