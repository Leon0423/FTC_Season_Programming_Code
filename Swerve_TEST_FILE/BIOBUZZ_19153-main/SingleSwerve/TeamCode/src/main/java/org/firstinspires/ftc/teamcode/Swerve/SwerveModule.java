package org.firstinspires.ftc.teamcode.Swerve;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.controller.PIDController;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveModuleState;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.util.MathUtils;
import org.firstinspires.ftc.teamcode.Swerve.config.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.config.PodConfig;

import java.util.HashMap;
import java.util.Map;

/**
 * FTC 版 Swerve 模組
 *
 *   驅動：DcMotorEx
 *   轉向：CRServo（例如 Axon）+ AnalogInput 絕對編碼器
 *   轉向 PID、模組狀態、角度工具改用 SolversLib：
 *     PIDController / SwerveModuleState / Rotation2d / MathUtils
 *   參考 SolversLib CoaxialSwerveModule / MotorEx / CRServoEx 加入：
 *     - 驅動功率 × cos(角度誤差)：輪子還沒轉到位時自動降速，減少打滑
 *       （只用在 setDesiredState；Pedro 的 setDesiredPower 交給 Pedro 自己的 cos 降速）
 *     - 硬體快取：功率變化太小就不寫入硬體，減少 loop 時間
 *   參考 Coxial_Swerve_GearRatio_1 加入編碼器合理檢查（見 7-2）：
 *     - 電壓超出 min/max（加邊界）、NaN、讀取例外 → 丟掉這筆，沿用上一筆有效角度
 *     - 連續多筆無效 → FAULT，這顆模組驅動與轉向都鎖 0；連續多筆有效才恢復
 *
 * ! 角度改成「每個 loop 呼叫一次 update() 讀取並快取」，getTurningPosition() 只回傳快取值
 * ! 誰負責呼叫 update()：SwerveSubsystem.periodic()、SwerveModulePod.move()、各測試 OpMode 的 loop
 *
 *   每顆 pod 的設定（電壓範圍、offset、PIDF）由 PodConfig 傳入。
 *   原本自寫的版本以註解保留在原位置，標示 [原自寫]。
 *
 * 角度換算流程（全部 rad）：
 *   電壓 → (V - minV) / (maxV - minV) → 原始角度 0 ~ 2π
 *        → 扣 offset → 方向 → 包到 -π ~ π
 *
 * 零點 offset 讀取順序：
 *   1. Control Hub Saved Preferences 有這顆 pod 的 key → 用存檔（存的是 rad）
 *   2. 找不到 key → 用 Constants 的 FallbackOffsetDeg（deg，讀取時換算成 rad）
 *
 * 檔案分區：
 *   1. 欄位：硬體
 *   2. 欄位：設定
 *   3. 欄位：零點 offset
 *   4. 欄位：轉向 PID 狀態
 *   5. 欄位：狀態快取（編碼器檢查 / 硬體寫入）
 *   6. 建構子
 *   7. 感測器讀取（含編碼器合理檢查）
 *   8. 零點 offset（讀取 / 存檔 / 清除）
 *   9. 控制輸出
 *  10. Telemetry 顯示
 *  11. 轉向 PID 計算
 *  12. 硬體寫入（含快取）
 *  13. 數學工具
 *  14. 內部類別：OffsetSource、EncoderHealth、ModuleState（[原自寫]）
 */
public class SwerveModule {

    // =====================================================================
    // 1. 欄位：硬體
    // =====================================================================

    private final DcMotorEx driveMotor;   // 驅動馬達
    private final CRServo turnServo;      // 轉向伺服
    private final AnalogInput turnEncoder; // 轉向絕對編碼器

    // =====================================================================
    // 2. 欄位：設定
    // =====================================================================

    private final String name;                       // pod 代號（telemetry 用，例如 "FL"）
    private final boolean absoluteEncoderReversed;   // 編碼器方向是否反轉
    private final double analogMinVolts;             // 單位 V：對應原始角度 0°
    private final double analogMaxVolts;             // 單位 V：對應原始角度 360°
    private final double invAnalogVoltsRange;        // 1 / (maxV - minV)，避免每圈除法
    private PidfGains turnPidf;                      // 這顆 pod 的轉向 PIDF（調參 OpMode 可即時更換）

    // =====================================================================
    // 3. 欄位：零點 offset
    // =====================================================================

    private final double fallbackOffsetDeg;          // 單位 deg：Constants 備用值（只在 loadOffset 換算）
    private final String offsetPrefKey;              // Saved Preferences 的 key（存 rad）
    private final SharedPreferences offsetPrefs;     // Control Hub Saved Preferences
    private double offsetRad;                        // 單位 rad，範圍 0 ~ 2π：目前使用中的 offset
    private OffsetSource offsetSource;               // 目前 offset 從哪裡來

    // =====================================================================
    // 4. 欄位：轉向 PID 狀態
    // =====================================================================

    /** SolversLib PID（取代 WPILib PIDController），增益用這顆 pod 自己的 PIDF */
    private final PIDController turningPidController;

    // [原自寫] 自己算 PID 用的狀態，已改用上面的 turningPidController
    // private final ElapsedTime pidTimer = new ElapsedTime();
    // private double integral = 0.0;
    // private double lastError = 0.0;
    // private ModuleState lastState = new ModuleState(0, 0);

    // 最後一次目標狀態以原生型別保存，避免每個 loop 配置 SwerveModuleState / Rotation2d
    private double lastTargetPower = 0.0;
    private double lastTargetAngleRad = 0.0;

    // =====================================================================
    // 5. 欄位：狀態快取
    // =====================================================================

    // 5-1 編碼器合理檢查（update() 更新）
    private EncoderHealth encoderHealth = EncoderHealth.FAULT; // 第一筆有效讀值後才變 OK
    private boolean hasEverValid = false;            // 開機後是否讀過任何一筆有效值
    private double cachedAngleRad = 0.0;                  // 單位 rad，-π ~ π：最近一筆有效角度（快取）
    private double lastVolts = 0.0;                  // 單位 V：最近一次讀到的電壓（不論有效與否）
    private int invalidStreak = 0;                   // 連續無效筆數
    private int validStreak = 0;                     // FAULT 時連續有效筆數
    private int invalidTotal = 0;                    // 開機後無效總筆數（telemetry 看雜訊多寡）

    // 5-1-1 轉向卡住 / 編碼器斷線保護（見 11-4，鎖死，不調）
    // ! 編碼器斷線讀到的是 0 V，仍在電壓邊界內，5-1 抓不到；不擋的話伺服會一直轉、輪子亂指還照樣出力
    private static final double kStallMinPower = 0.12;                    // 推得比這用力才算「有在推」
    private static final double kStallMoveRad = Math.toRadians(4.0);      // 單位 rad：動超過這麼多才算沒卡住
    private static final double kStallSec = 0.75;                         // 單位 s：推這麼久都沒動就停
    private static final double kStallRestSec = 0.5;                      // 單位 s：停這麼久再試 0.25 s
    private double stallAnchorRad = 0.0;                                  // 單位 rad：上一次「有在動」的位置
    private double stallSec = 0.0;                                        // 單位 s：已經推多久沒動（含休息）
    private long lastStallNanos = 0L;
    private boolean turnStalled = false;                                  // 真的動了才解除

    // 5-2 硬體寫入快取（最後一次實際寫入硬體的值；NaN 表示尚未寫過，確保首次 0.0 會實際下達以啟用 PWM）
    private static final long CRSERVO_INIT_DELAY_NANOS = 500_000_000L; // CRServo 啟用 PWM 後的初始化保護時間 (500 ms)
    private final long servoInitNanos;
    private double lastDrivePower = Double.NaN;
    private double lastTurnPower = Double.NaN;
    private DcMotor.ZeroPowerBehavior lastZeroPowerBehavior = null; // null = 還沒寫過

    // =====================================================================
    // 6. SwerveModule 建構子
    // =====================================================================

    public SwerveModule(HardwareMap hardwareMap, PodConfig config) {

        // 6-1 檢查電壓範圍（量錯或忘記填時直接報錯，不要讓角度算錯還繼續跑）
        checkVoltageRange(config);

        // 6-2 儲存設定
        this.name = config.podName;
        this.absoluteEncoderReversed = config.absoluteEncoderReversed;
        this.analogMinVolts = config.analogMinVolts;
        this.analogMaxVolts = config.analogMaxVolts;
        this.invAnalogVoltsRange = 1.0 / (config.analogMaxVolts - config.analogMinVolts);
        this.turnPidf = config.turnPidf;
        this.fallbackOffsetDeg = config.fallbackOffsetDeg;
        this.offsetPrefKey = config.offsetPrefKey;

        // 6-3 轉向 PID（F 不交給 SolversLib，見 11-3）
        turningPidController = new PIDController(turnPidf.kP, turnPidf.kI, turnPidf.kD);

        // 6-4 取得硬體
        driveMotor = hardwareMap.get(DcMotorEx.class, config.driveMotorName);
        turnServo = hardwareMap.get(CRServo.class, config.turnServoName);
        turnEncoder = hardwareMap.get(AnalogInput.class, config.turnEncoderName);

        // 6-5 設定方向
        driveMotor.setDirection(config.driveMotorReversed
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        turnServo.setDirection(config.turnServoReversed
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // 6-6 讀取零點 offset（Saved Preferences 優先，找不到才用 Constants）
        offsetPrefs = hardwareMap.appContext.getSharedPreferences(
                DriveConstants.kOffsetPrefsName, Context.MODE_PRIVATE);
        loadOffset();

        // 6-7 其他設定（立即送出 0.0 啟用 CRServo PWM 並鎖住驅動馬達，避免還沒初始化好馬達就動）
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        resetDriveEncoder();
        resetTurnPID();
        setDrivePower(0.0);
        setTurnPower(0.0);
        servoInitNanos = System.nanoTime();

        // 6-8 先讀一次角度，讓快取一開始就有值
        update();
    }

    // =====================================================================
    // 7. 感測器讀取
    // =====================================================================

    // ---------------------------------------------------------------------
    // 7-1 讀取（驅動 encoder、轉向角度、校正用原始值）
    // ---------------------------------------------------------------------

    /** 驅動輪累積行走距離 (m) */
    public double getDrivePositionMeters() {
        return driveMotor.getCurrentPosition() * ModuleConstants.kDriveTicks2Meter;
    }

    /** 驅動輪速度 (m/s) */
    public double getDriveVelocityMetersPerSecond() {
        return driveMotor.getVelocity() * ModuleConstants.kDriveTicks2Meter;
    }

    /** 驅動 encoder 歸零（歸零後仍用 setPower 開迴路控制） */
    public void resetDriveEncoder() {
        driveMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        driveMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * 轉向角度 (rad, -π ~ π)：最近一次 update() 通過檢查的角度（快取）
     * ! 不會重新讀硬體；loop 裡沒呼叫 update() 的話，這個值不會更新
     */
    public double getTurningPosition() {
        return cachedAngleRad;

        // [前版] 每次呼叫都直接讀編碼器，沒有合理檢查
        // return getAbsoluteEncoderRad();
    }

    /** 目前模組實際狀態（速度 + 角度），給 SwerveDriveOdometry 用 */
    /* public SwerveModuleState getState() {
        return new SwerveModuleState(getDriveVelocityMetersPerSecond(), new Rotation2d(getTurningPosition()));
    }

     */

    /** 絕對編碼器電壓 (V)：直接讀硬體，不做檢查（校正 / 診斷用） */
    public double getEncoderVolts() {
        return turnEncoder.getVoltage();
    }

    /**
     * 原始角度 (rad, 0 ~ 2π)：只用 min/max 電壓換算，還沒扣 offset、沒套方向
     * offset 就是「輪子朝正前方時」這個值
     * ! 直接讀硬體、不做檢查，只給校正 / 診斷畫面用，不要拿來控制
     */
    public double getRawAngleRad() {
        return voltsToRawAngleRad(getEncoderVolts());

        // [原自寫] 固定用 0V ~ getMaxVoltage() 當範圍
        // return turnEncoder.getVoltage() / turnEncoder.getMaxVoltage() * 2.0 * Math.PI;
    }

    /**
     * 絕對編碼器角度 (rad, -π ~ π)：原始角度 → 扣 offset → 方向 → 包到 -π ~ π
     * ! 直接讀硬體、不做檢查，控制請用 getTurningPosition()
     */
    public double getAbsoluteEncoderRad() {
        return rawToModuleAngleRad(getRawAngleRad());
    }

    // ---------------------------------------------------------------------
    // 7-2 編碼器合理檢查
    // ---------------------------------------------------------------------

    /**
     * 讀一次編碼器並檢查，通過才更新角度快取。每個 loop 呼叫一次，要在控制輸出之前。
     *
     * @return true = 這筆讀值有效
     */
    public boolean update() {
        // 7-2-1 讀電壓（讀取失敗也算一筆無效）
        double volts;
        try {
            volts = turnEncoder.getVoltage();
        } catch (RuntimeException e) {
            rejectSample();
            return false;
        }
        lastVolts = volts;

        // 7-2-2 電壓檢查：要在「這顆 pod 量到的 min/max ± 邊界」內
        if (!isVoltsValid(volts)) {
            rejectSample();
            return false;
        }

        // 7-2-3 通過 → 換算角度並更新快取
        // * 不做角度跳動檢查：loop 變慢時正常轉動也會被誤判成雜訊，反而害底盤停下
        acceptSample(rawToModuleAngleRad(voltsToRawAngleRad(volts)));
        return true;
    }

    /** 編碼器狀態：OK 才能出力 */
    public EncoderHealth getEncoderHealth() {
        return encoderHealth;
    }

    /** true = 編碼器正常，可以控制這顆模組 */
    public boolean isEncoderHealthy() {
        return encoderHealth == EncoderHealth.OK;
    }

    /** 開機後累計無效筆數 */
    public int getInvalidSampleTotal() {
        return invalidTotal;
    }

    /** 收下一筆有效讀值 */
    private void acceptSample(double newAngleRad) {
        cachedAngleRad = newAngleRad;
        invalidStreak = 0;

        // 7-2-4 開機第一筆有效 → 直接 OK；FAULT 中要連續多筆有效才恢復
        if (!hasEverValid) {
            hasEverValid = true;
            encoderHealth = EncoderHealth.OK;
        } else if (encoderHealth == EncoderHealth.FAULT) {
            validStreak++;
            if (validStreak >= ModuleConstants.kEncoderRecoverSamples) {
                encoderHealth = EncoderHealth.OK;
                validStreak = 0;
                resetTurnPID();
            }
        }
    }

    /** 丟掉一筆無效讀值：角度沿用上一筆有效值，連續太多筆就 FAULT */
    private void rejectSample() {
        invalidStreak++;
        invalidTotal++;
        validStreak = 0;
        if (invalidStreak >= ModuleConstants.kEncoderFaultSamples) {
            encoderHealth = EncoderHealth.FAULT;
            stop();
        }
    }

    // ---------------------------------------------------------------------
    // 7-3 角度換算（電壓 → 原始角度 → 模組角度）
    // ---------------------------------------------------------------------

    /** 電壓是否在合理範圍（這顆 pod 的 min/max 加上邊界） */
    private boolean isVoltsValid(double volts) {
        double margin = ModuleConstants.kAnalogValidMarginVolts;
        return !Double.isNaN(volts) && !Double.isInfinite(volts)
                && volts >= analogMinVolts - margin
                && volts <= analogMaxVolts + margin;
    }

    /** 電壓 (V) → 原始角度 (rad, 0 ~ 2π) */
    private double voltsToRawAngleRad(double volts) {
        // 7-3-1 電壓 → 0 ~ 1（超出量測範圍一點點時夾住，避免角度跳出 0 ~ 2π）
        double fraction = (volts - analogMinVolts) * invAnalogVoltsRange;
        fraction = clamp(fraction, 0.0, 1.0);

        // 7-3-2 0 ~ 1 → 0 ~ 2π
        return fraction * (2.0 * Math.PI);
    }

    /** 原始角度 (rad) → 扣 offset → 方向 → 包到 -π ~ π */
    private double rawToModuleAngleRad(double rawRad) {
        double angle = rawRad - offsetRad;
        angle *= (absoluteEncoderReversed ? -1.0 : 1.0);
        return angleWrap(angle);
    }

    // =====================================================================
    // 8. 零點 offset（讀取 / 存檔 / 清除）
    // =====================================================================

    /** 目前使用中的 offset (rad, 0 ~ 2π) */
    public double getOffsetRad() {
        return offsetRad;
    }

    /** 目前 offset 的來源（Saved Preferences 或 Constants） */
    public OffsetSource getOffsetSource() {
        return offsetSource;
    }

    /** 重新讀取 offset：Saved Preferences 有值就用存檔，沒有就用 Constants 備用值 */
    public void loadOffset() {
        // 8-1 Saved Preferences 有這個 key → 優先使用（存檔單位 rad）
        if (offsetPrefs.contains(offsetPrefKey)) {
            try {
                float savedRad = offsetPrefs.getFloat(offsetPrefKey, 0f);
                if (!Float.isNaN(savedRad) && !Float.isInfinite(savedRad)) {
                    offsetRad = savedRad;
                    offsetSource = OffsetSource.PREFERENCES;
                    return;
                }
            } catch (ClassCastException e) {
                // ! key 存在但型別不是 float（例如被別的程式存成字串），當作沒有存檔
            }
        }

        // 8-2 找不到存檔 → 用 Constants 備用值
        // ! deg → rad 只在這裡換算一次
        offsetRad = Math.toRadians(fallbackOffsetDeg);
        offsetSource = OffsetSource.CONSTANTS;
    }

    /**
     * 把「目前輪子方向」存成零點（輪子要先擺正朝前）
     *
     * @return true = 寫入 Saved Preferences 成功；false = 電壓不合理或寫入失敗，沒有存
     */
    public boolean saveCurrentAsOffset() {
        // 8-3 電壓不合理就不存，避免把雜訊存成零點
        double volts = getEncoderVolts();
        if (!isVoltsValid(volts)) return false;

        // 8-4 用原始角度（還沒扣 offset）當新的 offset，單位 rad
        double newOffsetRad = voltsToRawAngleRad(volts);

        // 8-5 寫入 Control Hub（commit 同步寫入，斷電也不會遺失）
        boolean ok = offsetPrefs.edit().putFloat(offsetPrefKey, (float) newOffsetRad).commit();
        if (ok) {
            offsetRad = newOffsetRad;
            offsetSource = OffsetSource.PREFERENCES;
        }
        return ok;
    }

    /** 刪除這顆 pod 的存檔，改回 Constants 備用值 */
    public void clearSavedOffset() {
        offsetPrefs.edit().remove(offsetPrefKey).commit();
        loadOffset();
    }

    // =====================================================================
    // 9. 控制輸出
    // =====================================================================

    /** 設定模組目標：速度 (m/s) + 角度（TeleOp / SwerveSubsystem 用） */
    public void setDesiredState(SwerveModuleState state) {
        // 9-1 速度太小就停止，避免輪子亂轉
        if (Math.abs(state.speedMetersPerSecond) < 0.001) {
            stop();
            return;
        }

        // 9-2 速度 (m/s) 換成功率比例，交給共用的輸出流程
        applyState(state.speedMetersPerSecond / DriveConstants.kPhysicalMaxSpeedMetersPerSecond,
                state.angle.getRadians(), false, true);
    }

    /**
     * 以功率設定模組目標（Pedro Pathing 的 SwervePod、ManualControl 直驅用）
     *
     * @param angleRad    目標輪向 (rad，0 = 正前方，逆時針為正)
     * @param power       驅動功率 (-1 ~ 1)
     * @param ignoreAngle true = 轉向伺服不出力（停車時保持目前輪向）
     */
    public void setDesiredPower(double angleRad, double power, boolean ignoreAngle) {
        // * 降速由呼叫端負責，這裡不再乘 cos：
        // * Pedro 的 Swerve.applyDrive() 乘四輪平均 |cos(角度誤差)|；ManualControl 乘自己的輪向對齊比例
        applyState(power, angleRad, ignoreAngle, false);
    }

    /**
     * 只轉向、不驅動，直接追目標角度（PIDF 調參用）
     *
     * @param targetRad 目標輪向 (rad，0 = 正前方，逆時針為正)
     */
    public void runTurnOnly(double targetRad) {
        // ! 編碼器 FAULT 時角度不可信，不出力
        if (!isEncoderHealthy()) {
            stop();
            return;
        }

        // ! 不做 optimize（不會翻 180°），目標角度就是輪子實際要轉到的角度
        lastTargetPower = 0.0;
        lastTargetAngleRad = targetRad;
        setDrivePower(0);
        setTurnPower(calculateTurn(getTurningPosition(), targetRad));
    }

    /**
     * 只驅動、不轉向，直接把功率寫給驅動馬達（測試馬達方向用）
     *
     * @param power 驅動功率 (-1 ~ 1)，正值 = 依目前 Reversed 設定的「正轉」
     */
    public void runDriveOnly(double power) {
        // ! 不做 optimize，也不乘 cos：正功率一定照原方向轉，才看得出馬達方向對不對
        // ! 不檢查編碼器健康：這裡不需要角度，轉向伺服也不出力
        lastTargetPower = power;
        lastTargetAngleRad = getTurningPosition();
        setDrivePower(clamp(power, -1.0, 1.0));
        setTurnPower(0);
        resetTurnPID();
    }

    /**
     * 轉向伺服直接給功率、不跑 PID（分階段調參的斜坡 / 繼電器測試與開迴路靜摩擦辨識用）
     *
     * @param power 轉向功率 (-1 ~ 1)，正值 = 角度變大的方向
     */
    public void runTurnOpenLoop(double power) {
        // ! 編碼器 FAULT 時角度不可信，測試也沒意義，不出力
        if (!isEncoderHealthy()) {
            stop();
            return;
        }
        lastTargetPower = 0.0;
        setDrivePower(0);
        setTurnPower(clamp(power, -1.0, 1.0));
        resetTurnPID();
    }

    /** 即時更換轉向 PIDF（調參用），並清掉 PID 累積值 */
    public void setTurnPidf(PidfGains gains) {
        turnPidf = gains;
        turningPidController.setPID(gains.kP, gains.kI, gains.kD);
        resetTurnPID();
    }

    /** 目前使用中的轉向 PIDF */
    public PidfGains getTurnPidf() {
        return turnPidf;
    }

    /** 最後一次寫入轉向伺服的功率 (-1 ~ 1) */
    public double getLastTurnPower() {
        return lastTurnPower;
    }

    /** 停止驅動與轉向 */
    public void stop() {
        setDrivePower(0);
        setTurnPower(0);
        resetTurnPID();
    }

    /** 設定驅動馬達的零功率行為（BRAKE / FLOAT） */
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        // * Pedro 的 Swerve.drive() 每個 loop 都會呼叫這裡，設定沒變就不寫入硬體
        if (behavior == lastZeroPowerBehavior) return;
        driveMotor.setZeroPowerBehavior(behavior);
        lastZeroPowerBehavior = behavior;
    }

    /**
     * 共用輸出流程：最佳化 →（可選）驅動功率 × cos(角度誤差) → 轉向 PIDF
     *
     * @param cosScaling true = 自己乘 cos 降速（TeleOp）；false = 外部已處理（Pedro）
     */
    private void applyState(double power, double angleRad, boolean ignoreAngle, boolean cosScaling) {
        // 9-3-0 編碼器 FAULT：角度不可信，驅動與轉向都不出力（避免輪子歪著拖車）
        if (!isEncoderHealthy()) {
            stop();
            return;
        }

        // 9-3 零物件配置最佳化：轉向最多只轉 90°（與 SwerveModuleState.optimize 數學等價）
        double current = getTurningPosition();
        double targetAngle = angleRad;
        double drivePower = power;
        double angleError = angleWrap(targetAngle - current);
        if (Math.abs(angleError) > Math.PI / 2.0) {
            drivePower = -drivePower;
            targetAngle = angleWrap(targetAngle + Math.PI);
            angleError = angleWrap(targetAngle - current);
        }
        lastTargetPower = drivePower;
        lastTargetAngleRad = targetAngle;

        // 9-3-1 轉向卡住：驅動先停，轉向由 11-4 決定休息或再試
        // * 輪子已經差不多對準時照常出力，機構真的卡死也還能開
        if (turnStalled && !ignoreAngle && Math.abs(angleError) > Math.toRadians(15.0)) drivePower = 0.0;

        // 9-4 驅動馬達輸出：功率 × cos(角度誤差)（最佳化後 |angleError| ≤ 90°，cos ≥ 0）
        if (cosScaling) {
            drivePower *= Math.cos(angleError);
        }
        double clampedDrivePower = clamp(drivePower, -1.0, 1.0);
        setDrivePower(clampedDrivePower);

        // 9-5 轉向伺服輸出（F 項乘上對應驅動馬達功率比例 |clampedDrivePower|）
        if (ignoreAngle) {
            setTurnPower(0);
            resetTurnPID();
        } else {
            setTurnPower(limitStall(current, calculateTurn(current, targetAngle, Math.abs(clampedDrivePower))));
        }
    }

    // =====================================================================
    // 10. Telemetry 顯示
    // =====================================================================

    /** pod 代號（例如 "FL"） */
    public String getName() {
        return name;
    }

    /** 除錯資料（給 Pedro 的 debug() 用），角度一律轉成 deg 顯示 */
    public Map<String, Object> getDebugMap() {
        Map<String, Object> map = new HashMap<>();
        map.put("angleDeg", Math.toDegrees(getTurningPosition()));
        // * raw / volts 用 update() 讀到的那一筆，不再多讀一次硬體
        map.put("rawDeg", Math.toDegrees(voltsToRawAngleRad(lastVolts)));
        map.put("offsetDeg", Math.toDegrees(offsetRad));
        map.put("offsetSource", offsetSource.toString());
        map.put("encoderVolts", lastVolts);
        map.put("encoderHealth", encoderHealth.toString());
        map.put("encoderInvalidTotal", invalidTotal);
        map.put("turnStalled", turnStalled);
        map.put("targetDeg", Math.toDegrees(lastTargetAngleRad));
        map.put("drivePower", lastDrivePower);
        map.put("turnPower", lastTurnPower);
        return map;
    }

    /** 取代 SmartDashboard：在 OpMode 的 loop 裡呼叫，再 telemetry.update() */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Swerve[" + name + "] state", "pwr=%.2f, target=%.1f°",
                lastTargetPower, Math.toDegrees(lastTargetAngleRad));
        telemetry.addData("Swerve[" + name + "] angle", "%.1f°", Math.toDegrees(getTurningPosition()));
        telemetry.addData("Swerve[" + name + "] raw", "%.1f° (%.3f V)",
                Math.toDegrees(voltsToRawAngleRad(lastVolts)), lastVolts);
        telemetry.addData("Swerve[" + name + "] encoder", "%s（無效累計 %d 筆）",
                encoderHealth, invalidTotal);
        telemetry.addData("Swerve[" + name + "] offset", "%.1f° (%s)",
                Math.toDegrees(offsetRad), offsetSource);
        telemetry.addData("Swerve[" + name + "] power", "drive=%.3f, turn=%.3f", lastDrivePower, lastTurnPower);
    }

    // =====================================================================
    // 11. 轉向 PIDF 計算
    // =====================================================================

    /** 連續輸入 (-π ~ π) 的 PIDF，回傳伺服功率 -1 ~ 1（無驅動負載時 drivePowerRate = 0） */
    private double calculateTurn(double currentRad, double targetRad) {
        return calculateTurn(currentRad, targetRad, 0.0);
    }

    /** 連續輸入 (-π ~ π) 的 PIDF，F 項依對應驅動馬達功率比例縮放，回傳伺服功率 -1 ~ 1 */
    private double calculateTurn(double currentRad, double targetRad, double drivePowerRate) {
        // 11-1 誤差先包到 -π ~ π（處理連續輸入，SolversLib PID 沒有 enableContinuousInput）
        double errorRad = angleWrap(targetRad - currentRad);

        // 11-2 死區：誤差夠小就不動
        if (Math.abs(errorRad) < ModuleConstants.kTurningDeadbandRad) {
            turningPidController.reset();
            return 0.0;
        }

        // 11-3 PID：目標值 0、量測值 = −誤差 → 內部誤差 = 0 − (−errorRad) = errorRad
        //      F：依對應驅動馬達功率比例（0 ~ 1）縮放的靜摩擦前饋
        // ! 不可寫成 calculate(0.0, errorRad)（量測 0、目標 = 誤差）：
        // ! SolversLib 換目標值時會先把「上一次誤差」覆蓋成這次的誤差，D 項永遠是 0
        // ! 不用 SolversLib 的 kF（它是 kF × 目標值，目標值固定 0，等於沒有）
        double output = turningPidController.calculate(-errorRad, 0.0)
                + turnPidf.kF * drivePowerRate * Math.signum(errorRad);
        return clamp(output, -1.0, 1.0);

        // [原自寫] 自己算的 PID
        // double dt = pidTimer.seconds();
        // pidTimer.reset();
        // if (Math.abs(error) < ModuleConstants.kTurningDeadbandRad) {
        //     integral = 0.0;
        //     lastError = error;
        //     return 0.0;
        // }
        // double derivative = 0.0;
        // if (dt > 1e-4 && dt < 0.5) {
        //     integral += error * dt;
        //     derivative = (error - lastError) / dt;
        // }
        // lastError = error;
        // double output = ModuleConstants.kPTurning * error
        //         + ModuleConstants.kITurning * integral
        //         + ModuleConstants.kDTurning * derivative;
        // return clamp(output, -1.0, 1.0);
    }

    /**
     * 11-4 推很久都沒轉 → 休息一下再試，避免伺服堵轉發熱、編碼器斷線時一直轉
     *
     * @return 真正要輸出的轉向功率
     */
    private double limitStall(double currentRad, double power) {
        long now = System.nanoTime();
        double dtSec = Math.min(0.1, (now - lastStallNanos) * 1e-9);
        lastStallNanos = now;
        if (Math.abs(angleWrap(currentRad - stallAnchorRad)) >= kStallMoveRad) {
            stallAnchorRad = currentRad;
            stallSec = 0.0;
            turnStalled = false;
            return power;
        }
        if (Math.abs(power) < kStallMinPower) return power;   // 沒在用力，不計時
        stallSec += dtSec;
        if (stallSec <= kStallSec) return power;
        turnStalled = true;
        // * 退回一部分就好、不從 0 開始：輪子鬆開後很快就能恢復
        if (stallSec > kStallSec + kStallRestSec) stallSec = kStallSec - 0.25;
        return 0.0;
    }

    /** true = 轉向一直推不動（卡住、伺服或編碼器斷線） */
    public boolean isTurnStalled() {
        return turnStalled;
    }

    /** 清除 PID 累積值 */
    private void resetTurnPID() {
        turningPidController.reset();

        // [原自寫]
        // integral = 0.0;
        // lastError = 0.0;
        // pidTimer.reset();
    }

    // =====================================================================
    // 12. 硬體寫入（含快取，參考 SolversLib MotorEx / CRServoEx 的 setPower）
    //     規則：跟上次寫入的差距超過容許值才寫；要改成 0 時一定寫（確保能停下來）
    // =====================================================================

    private void setDrivePower(double power) {
        if (power != 0.0 && (System.nanoTime() - servoInitNanos) < CRSERVO_INIT_DELAY_NANOS) {
            power = 0.0;
        }
        if (shouldWrite(power, lastDrivePower, ModuleConstants.kDriveCachingTolerance)) {
            driveMotor.setPower(power);
            lastDrivePower = power;
        }
    }

    private void setTurnPower(double power) {
        if (shouldWrite(power, lastTurnPower, ModuleConstants.kTurnCachingTolerance)) {
            turnServo.setPower(power);
            lastTurnPower = power;
        }
    }

    private static boolean shouldWrite(double power, double lastPower, double tolerance) {
        return Double.isNaN(lastPower)
                || Math.abs(power - lastPower) > tolerance
                || (power == 0 && lastPower != 0);
    }

    // =====================================================================
    // 13. 數學工具（改接 SolversLib MathUtils）
    // =====================================================================

    /** 把角度包到 -π ~ π */
    public static double angleWrap(double rad) {
        return MathUtils.normalizeRadians(rad, false);

        // [原自寫]
        // while (rad > Math.PI) rad -= 2.0 * Math.PI;
        // while (rad < -Math.PI) rad += 2.0 * Math.PI;
        // return rad;
    }

    /** 把數值限制在 min ~ max */
    private static double clamp(double v, double min, double max) {
        return MathUtils.clamp(v, min, max);

        // [原自寫]
        // return Math.max(min, Math.min(max, v));
    }

    /** 檢查電壓範圍：0 ≤ min < max ≤ 類比輸入上限 */
    private static void checkVoltageRange(PodConfig config) {
        double min = config.analogMinVolts;
        double max = config.analogMaxVolts;
        boolean valid = !Double.isNaN(min) && !Double.isNaN(max)
                && min >= 0.0
                && max <= ModuleConstants.kAnalogInputMaxVolts
                && max > min;
        if (!valid) {
            throw new IllegalArgumentException("Swerve[" + config.podName
                    + "] 電壓範圍錯誤：min=" + min + " V, max=" + max
                    + " V（需 0 ≤ min < max ≤ " + ModuleConstants.kAnalogInputMaxVolts + "）");
        }
    }

    // =====================================================================
    // 14. 內部類別
    // =====================================================================

    /** offset 來源 */
    public enum OffsetSource {
        PREFERENCES,   // Control Hub Saved Preferences 存檔
        CONSTANTS      // Constants 的 FallbackOffsetDeg
    }

    /** 編碼器狀態 */
    public enum EncoderHealth {
        OK,            // 讀值正常，可以出力
        FAULT          // 還沒讀到有效值，或連續多筆無效；驅動與轉向鎖 0
    }

    // 14-1 ModuleState
    //     [原自寫] 取代 WPILib 的 SwerveModuleState，
    //     已改用 SolversLib 的 SwerveModuleState（angle 是 Rotation2d）。

    // public static class ModuleState {
    //     public double speedMetersPerSecond;
    //     public double angleRad;
    //
    //     public ModuleState(double speedMetersPerSecond, double angleRad) {
    //         this.speedMetersPerSecond = speedMetersPerSecond;
    //         this.angleRad = angleRad;
    //     }
    //
    //     /** 若目標角度與目前角度差超過 90°，反轉輪速並把角度轉 180°，讓轉向最多只轉 90° */
    //     public static ModuleState optimize(ModuleState desired, double currentAngleRad) {
    //         double delta = angleWrap(desired.angleRad - currentAngleRad);
    //         if (Math.abs(delta) > Math.PI / 2.0) {
    //             return new ModuleState(-desired.speedMetersPerSecond,
    //                     angleWrap(desired.angleRad + Math.PI));
    //         }
    //         return new ModuleState(desired.speedMetersPerSecond, desired.angleRad);
    //     }
    //
    //     @Override
    //     public String toString() {
    //         return String.format("v=%.2f m/s, a=%.1f°", speedMetersPerSecond, Math.toDegrees(angleRad));
    //     }
    // }
}
