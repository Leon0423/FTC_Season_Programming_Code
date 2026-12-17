package org.firstinspires.ftc.teamcode.Swerve;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.controller.PIDController;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveModuleState;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.util.MathUtils;
import org.firstinspires.ftc.teamcode.Swerve.config.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.config.PodConfig;

import java.util.HashMap;
import java.util.Map;

/**
 * 單顆 Swerve 模組
 *
 * 硬體：
 *   - 驅動：DcMotor，沒有 encoder，只用 setPower 開迴路控制
 *   - 轉向：CRServo（例如 Axon）+ AnalogInput 絕對編碼器，PIDF 追角度
 *
 * 每個 loop：
 *   1. update() 讀一次編碼器並快取角度，之後的控制都用快取值
 *      ! 誰負責呼叫：SwerveSubsystem.periodic()、SwerveModulePod.move()、各測試 OpMode 的 loop
 *   2. 輸出（setDesiredState / setDesiredPower / runTurnOnly …）
 *   3. 功率變化太小就不寫入硬體（寫入快取），減少 loop 時間
 *
 * 速度 → 功率（setDesiredState）：
 *   功率 = (kS × sign(v) + kV × v) × 電壓倍率 × 四輪平均 |cos|（兩個倍率由 SwerveSubsystem 傳入）
 *
 * 角度換算（全部 rad）：
 *   電壓 → (V − minV) / (maxV − minV) → 原始角度 0 ~ 2π → 扣 offset → 方向 → 包到 -π ~ π
 *
 * 零點 offset 讀取順序：
 *   1. Control Hub Saved Preferences 有這顆 pod 的 key → 用存檔（存的是 rad）
 *   2. 找不到 key → 用 Constants 的 fallbackOffsetDeg（deg，讀取時換算成 rad）
 *
 * 檔案分區：
 *   1. 欄位：硬體與設定
 *   2. 欄位：狀態
 *   3. 建構子
 *   4. 感測器讀取
 *   5. 零點 offset
 *   6. 控制輸出
 *   7. Telemetry / 除錯
 *   8. 內部計算
 */
public class SwerveModule {

    // =====================================================================
    // 1. 欄位：硬體與設定
    // =====================================================================

    // 1-1 硬體
    private final DcMotor driveMotor;        // 驅動馬達（沒有 encoder）
    private final CRServo turnServo;         // 轉向伺服
    private final AnalogInput turnEncoder;   // 轉向絕對編碼器

    // 1-2 設定（來自 PodConfig）
    private final String name;                     // pod 代號，例如 "FL"
    private final boolean encoderReversed;         // 編碼器方向（跟轉向伺服一致）
    private final double analogMinVolts;           // 單位 V，對應原始角度 0°
    private final double analogMaxVolts;           // 單位 V，對應原始角度 360°
    private final double fallbackOffsetDeg;        // 單位 deg，Constants 備用值（只在 loadOffset 換算）
    private final String offsetPrefKey;            // Saved Preferences 的 key（存 rad）
    private final SharedPreferences offsetPrefs;   // Control Hub Saved Preferences

    // 1-3 轉向 PIDF（調參 OpMode 可即時更換）
    private PidfGains turnPidf;
    private final PIDController turningPidController;

    // =====================================================================
    // 2. 欄位：狀態
    // =====================================================================

    // 2-1 角度
    private double offsetRad;              // 單位 rad，範圍 0 ~ 2π：目前使用中的 offset
    private boolean offsetSaved;           // true = offset 來自 Saved Preferences
    private double cachedAngleRad = 0.0;   // 單位 rad，範圍 -π ~ π：update() 讀到的角度
    private double lastTargetRad = 0.0;    // 單位 rad：最後一次的目標輪向（optimize 後）

    // 2-2 硬體寫入快取（最後一次實際寫入硬體的值）
    private double lastDrivePower = 0.0;
    private double lastTurnPower = 0.0;
    private DcMotor.ZeroPowerBehavior lastZeroPowerBehavior = null;   // null = 還沒寫過

    // =====================================================================
    // 3. 建構子
    // =====================================================================

    public SwerveModule(HardwareMap hardwareMap, PodConfig config) {
        // 3-1 儲存設定
        name = config.podName;
        encoderReversed = config.turnServoReversed;
        analogMinVolts = config.analogMinVolts;
        analogMaxVolts = config.analogMaxVolts;
        fallbackOffsetDeg = config.fallbackOffsetDeg;
        offsetPrefKey = config.offsetPrefKey;
        turnPidf = config.turnPidf;
        // * F 不交給 SolversLib，在 calculateTurn() 自己加
        turningPidController = new PIDController(turnPidf.kP, turnPidf.kI, turnPidf.kD);

        // 3-2 取得硬體並設定方向
        driveMotor = hardwareMap.get(DcMotor.class, config.driveMotorName);
        turnServo = hardwareMap.get(CRServo.class, config.turnServoName);
        turnEncoder = hardwareMap.get(AnalogInput.class, config.turnEncoderName);
        driveMotor.setDirection(config.driveMotorReversed
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        turnServo.setDirection(config.turnServoReversed
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // 3-3 讀取零點 offset（Saved Preferences 優先，找不到才用 Constants）
        offsetPrefs = hardwareMap.appContext.getSharedPreferences(
                DriveConstants.kOffsetPrefsName, Context.MODE_PRIVATE);
        loadOffset();

        // 3-4 驅動馬達模式
        // ! 驅動馬達沒有接 encoder，只能用 RUN_WITHOUT_ENCODER（setPower 開迴路）
        driveMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turningPidController.reset();

        // 3-5 先讀一次角度，讓快取一開始就有值
        update();
    }

    // =====================================================================
    // 4. 感測器讀取
    // =====================================================================

    /** 讀一次編碼器並更新角度快取；每個 loop 呼叫一次，要在控制輸出之前 */
    public void update() {
        cachedAngleRad = rawToModuleAngleRad(voltsToRawAngleRad(turnEncoder.getVoltage()));
    }

    /**
     * 轉向角度 (rad, -π ~ π)：最近一次 update() 的快取值
     * ! 不會重新讀硬體；loop 裡沒呼叫 update() 的話，這個值不會更新
     */
    public double getTurningPosition() {
        return cachedAngleRad;
    }

    /**
     * 原始角度 (rad, 0 ~ 2π)：只用 min / max 電壓換算，還沒扣 offset、沒套方向
     * offset 就是「輪子朝正前方時」的這個值
     * ! 直接讀硬體，只給校正畫面用
     */
    public double getRawAngleRad() {
        return voltsToRawAngleRad(turnEncoder.getVoltage());
    }

    // =====================================================================
    // 5. 零點 offset
    // =====================================================================

    /** 目前使用中的 offset (rad, 0 ~ 2π) */
    public double getOffsetRad() {
        return offsetRad;
    }

    /** true = offset 來自 Saved Preferences；false = Constants 備用值 */
    public boolean isOffsetSaved() {
        return offsetSaved;
    }

    /**
     * 把「目前輪子方向」存成零點（輪子要先擺正朝前）
     *
     * @return true = 寫入 Saved Preferences 成功
     */
    public boolean saveCurrentAsOffset() {
        // 5-1 用原始角度（還沒扣 offset）當新的 offset，單位 rad
        double newOffsetRad = getRawAngleRad();

        // 5-2 寫入 Control Hub（commit 同步寫入，斷電也不會遺失）
        boolean ok = offsetPrefs.edit().putFloat(offsetPrefKey, (float) newOffsetRad).commit();
        if (ok) {
            offsetRad = newOffsetRad;
            offsetSaved = true;
        }
        return ok;
    }

    /** 刪除這顆 pod 的存檔，改回 Constants 備用值 */
    public void clearSavedOffset() {
        offsetPrefs.edit().remove(offsetPrefKey).commit();
        loadOffset();
    }

    /** 讀取 offset：Saved Preferences 有值就用存檔，沒有就用 Constants 備用值 */
    private void loadOffset() {
        offsetSaved = offsetPrefs.contains(offsetPrefKey);
        // ! deg → rad 只在這裡換算一次
        offsetRad = offsetSaved
                ? offsetPrefs.getFloat(offsetPrefKey, 0f)
                : Math.toRadians(fallbackOffsetDeg);
    }

    // =====================================================================
    // 6. 控制輸出
    // =====================================================================

    /**
     * 設定模組目標：速度 (m/s) + 角度（SwerveSubsystem 用）
     *
     * @param state        目標速度 (m/s) + 輪向
     * @param voltageScale 標稱電壓 / 補償電壓（關補償時為 1）
     * @param driveScale   四輪平均 |cos(角度誤差)|，範圍 0 ~ 1
     */
    public void setDesiredState(SwerveModuleState state, double voltageScale, double driveScale) {
        // 6-1 速度太小就停止，避免輪子亂轉
        double speedMps = state.speedMetersPerSecond;
        if (Math.abs(speedMps) < ModuleConstants.kMinDriveSpeedMps) {
            stop();
            return;
        }

        // 6-2 速度 → 12 V 下的功率（前饋 kS·sign(v) + kV·v）→ 電壓補償 → 四輪共用降速
        // * 奇函數：optimize 把速度翻正負號時，功率也只翻正負號
        double power12 = DriveConstants.kDriveKsPower * Math.signum(speedMps)
                + DriveConstants.kDriveKvPowerPerMps * speedMps;
        applyState(power12 * voltageScale * driveScale, state.angle.getRadians(), false);
    }

    /**
     * 以功率設定模組目標（Pedro 的 SwerveModulePod、測試 OpMode 用）
     * Pedro 的 Swerve.applyDrive() 已經乘上四輪平均 |cos(角度誤差)|，這裡不再乘一次
     *
     * @param angleRad    目標輪向 (rad，0 = 正前方，逆時針為正)
     * @param power       驅動功率 (-1 ~ 1)
     * @param ignoreAngle true = 轉向伺服不出力（停車時保持目前輪向）
     */
    public void setDesiredPower(double angleRad, double power, boolean ignoreAngle) {
        applyState(power, angleRad, ignoreAngle);
    }

    /**
     * 只轉向、不驅動，直接追目標角度（PIDF 調參用）
     * ! 不做 optimize（不會翻 180°），目標角度就是輪子實際要轉到的角度
     */
    public void runTurnOnly(double targetRad) {
        lastTargetRad = targetRad;
        setDrivePower(0);
        setTurnPower(calculateTurn(cachedAngleRad, targetRad));
    }

    /**
     * 只驅動、不轉向（測試馬達方向用）
     * ! 不做 optimize：正功率一定照原方向轉，才看得出馬達方向對不對
     */
    public void runDriveOnly(double power) {
        lastTargetRad = cachedAngleRad;
        setDrivePower(MathUtils.clamp(power, -1.0, 1.0));
        setTurnPower(0);
        turningPidController.reset();
    }

    /** 轉向伺服直接給功率、不跑 PID（分階段調參的斜坡 / 繼電器測試用） */
    public void runTurnOpenLoop(double power) {
        setDrivePower(0);
        setTurnPower(MathUtils.clamp(power, -1.0, 1.0));
        turningPidController.reset();
    }

    /** 即時更換轉向 PIDF（調參用），並清掉 PID 累積值 */
    public void setTurnPidf(PidfGains gains) {
        turnPidf = gains;
        turningPidController.setPID(gains.kP, gains.kI, gains.kD);
        turningPidController.reset();
    }

    /** 目前的轉向 PIDF */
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
        turningPidController.reset();
    }

    /** 設定驅動馬達的零功率行為（BRAKE / FLOAT）；設定沒變就不寫入硬體 */
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        // * Pedro 的 Swerve.drive() 每個 loop 都會呼叫這裡，所以要擋重複寫入
        if (behavior == lastZeroPowerBehavior) return;
        driveMotor.setZeroPowerBehavior(behavior);
        lastZeroPowerBehavior = behavior;
    }

    /**
     * 共用輸出流程：最佳化 → 驅動功率 → 轉向 PIDF
     * 降速（四輪平均 |cos|）由呼叫端先乘進 power
     */
    private void applyState(double power, double angleRad, boolean ignoreAngle) {
        // 6-3 最佳化：誤差超過 90° 就把目標轉 180°、功率反向，轉向最多只轉 90°
        double current = cachedAngleRad;
        double targetRad = angleWrap(angleRad);
        if (Math.abs(angleWrap(targetRad - current)) > Math.PI / 2.0) {
            targetRad = angleWrap(targetRad + Math.PI);
            power = -power;
        }
        lastTargetRad = targetRad;

        // 6-4 驅動馬達輸出
        setDrivePower(MathUtils.clamp(power, -1.0, 1.0));

        // 6-5 轉向伺服輸出
        if (ignoreAngle) {
            setTurnPower(0);
            turningPidController.reset();
        } else {
            setTurnPower(calculateTurn(current, targetRad));
        }
    }

    // =====================================================================
    // 7. Telemetry / 除錯
    // =====================================================================

    /** pod 代號，例如 "FL" */
    public String getName() {
        return name;
    }

    /** 除錯資料（給 Pedro 的 debug() 用），角度一律轉成 deg */
    public Map<String, Object> getDebugMap() {
        Map<String, Object> map = new HashMap<>();
        map.put("angleDeg", Math.toDegrees(cachedAngleRad));
        map.put("targetDeg", Math.toDegrees(lastTargetRad));
        map.put("drivePower", lastDrivePower);
        map.put("turnPower", lastTurnPower);
        return map;
    }

    /**
     * 對準程度 |cos(目標輪向 − 目前輪向)|，範圍 0 ~ 1（SwerveSubsystem 算四輪平均用）
     * 取絕對值後跟 optimize 無關：差 θ 或差 θ ± 180° 的結果相同
     */
    public double getAlignmentCos(double targetRad) {
        return Math.abs(Math.cos(angleWrap(targetRad - cachedAngleRad)));
    }

    /** 輪向誤差 (rad，-π ~ π)：上一次目標輪向（optimize 後）− 目前輪向 */
    public double getAngleErrorRad() {
        return angleWrap(lastTargetRad - cachedAngleRad);
    }

    // =====================================================================
    // 8. 內部計算
    // =====================================================================

    /** 電壓 (V) → 原始角度 (rad, 0 ~ 2π)；超出量測範圍一點點時夾住 */
    private double voltsToRawAngleRad(double volts) {
        double fraction = (volts - analogMinVolts) / (analogMaxVolts - analogMinVolts);
        return MathUtils.clamp(fraction, 0.0, 1.0) * 2.0 * Math.PI;
    }

    /** 原始角度 (rad) → 扣 offset → 方向 → 包到 -π ~ π */
    private double rawToModuleAngleRad(double rawRad) {
        double angle = rawRad - offsetRad;
        return angleWrap(encoderReversed ? -angle : angle);
    }

    /** 連續輸入 (-π ~ π) 的轉向 PIDF，回傳伺服功率 -1 ~ 1 */
    private double calculateTurn(double currentRad, double targetRad) {
        // 8-1 誤差先包到 -π ~ π（處理連續輸入）
        double errorRad = angleWrap(targetRad - currentRad);

        // 8-2 死區：誤差夠小就不動，積分一併清掉
        if (Math.abs(errorRad) < ModuleConstants.kTurningDeadbandRad) {
            turningPidController.reset();
            return 0.0;
        }

        // 8-3 PID：目標值 0、量測值 = −誤差 → 內部誤差 = errorRad；F 依誤差方向補 kF
        // ! 不可寫成 calculate(0.0, errorRad)：SolversLib 換目標值時會覆蓋上一次誤差，D 項永遠是 0
        double output = turningPidController.calculate(-errorRad, 0.0)
                + turnPidf.kF * Math.signum(errorRad);
        return MathUtils.clamp(output, -1.0, 1.0);
    }

    /** 驅動馬達寫入（經過寫入快取，見 shouldWrite） */
    private void setDrivePower(double power) {
        if (shouldWrite(power, lastDrivePower)) {
            driveMotor.setPower(power);
            lastDrivePower = power;
        }
    }

    /** 轉向伺服寫入（經過寫入快取，見 shouldWrite） */
    private void setTurnPower(double power) {
        if (shouldWrite(power, lastTurnPower)) {
            turnServo.setPower(power);
            lastTurnPower = power;
        }
    }

    /** 寫入快取：跟上次寫入的差距超過容許值才寫；要改成 0 時一定寫（確保能停下來） */
    private static boolean shouldWrite(double power, double lastPower) {
        return Math.abs(power - lastPower) > ModuleConstants.kPowerCachingTolerance
                || (power == 0 && lastPower != 0);
    }

    /** 把角度包到 -π ~ π */
    public static double angleWrap(double rad) {
        return MathUtils.normalizeRadians(rad, false);
    }
}
