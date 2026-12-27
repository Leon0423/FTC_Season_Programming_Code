package org.firstinspires.ftc.teamcode.Swerve.core;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PodConfig;

import java.util.HashMap;
import java.util.Map;
import java.util.function.LongSupplier;

/**
 * 單顆 Swerve 模組
 *
 * 硬體：
 *   - 驅動：DcMotor，沒有 encoder，只用 setPower 開迴路控制
 *   - 轉向：CRServo（例如 Axon）+ AnalogInput 絕對編碼器，TurnController 追角度
 *
 * 每個 loop：
 *   1. update() 讀一次編碼器並快取角度，之後的控制都用快取值
 *      ! 誰負責呼叫：SwerveSubsystem.periodic()、SwerveModulePod.getAngle()、Test_2 的 loop
 *   2. 輸出（setDesiredState / setDesiredPower / runTurnOnly …）
 *   3. 功率變化太小就不寫入硬體（寫入快取），減少 loop 時間；太久沒寫會補寫一次
 *
 * 速度 → 功率（setDesiredState）：
 *   功率 = (kS × sign(v) + kV × v) × 電壓倍率 × 對準降速（兩個倍率由 SwerveSubsystem 傳入）
 *
 * 收油煞車（applyState 6-4）：
 *   ! REV Hub 的馬達驅動：功率跟車子同方向、但比目前車速低時，只會「滑行」不會煞車；
 *   ! 功率 0（BRAKE）或反向才有煞車力。所以搖桿收一半、自動減速時，車子會一直滑
 *   * 解法：輪子實際速度（Pinpoint 換算）比目標快太多的那一圈，功率給 0 → 真的減速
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

    // 1-2 設定
    private final PodConfig config;                // 這顆 pod 的名稱、方向、電壓範圍（Constants 2-6）
    private final SharedPreferences offsetPrefs;   // Control Hub Saved Preferences（存零點，單位 rad）

    // 1-3 轉向控制（增益可由調參 OpMode 即時更換）
    private PidfGains turnPidf;
    private final TurnController turnController = new TurnController();
    private boolean driveReversed;           // 驅動馬達反轉（調參網頁「輪子方向」可以即時改）
    private double driveKsPower = DriveConstants.kDriveKsPower;               // 單位 power
    private double driveKvPowerPerMps = DriveConstants.kDriveKvPowerPerMps;   // 單位 power / (m/s)

    // 1-4 時鐘（單位 ns）：實車用系統時間，DesktopSim 會換成模擬時間
    public static LongSupplier nanoClock = System::nanoTime;

    // 1-5 補寫週期：每顆錯開一點，避免全部擠在同一圈
    private static int createdCount = 0;
    private final double refreshSec =
            ModuleConstants.kPowerRefreshSec * (1.0 + 0.1 * (createdCount++ % 4));   // 單位 s

    // 1-6 壞讀數判斷（鎖死，不調）：角度變化超過「伺服最快轉速 × 1.5 × 時間 + 5°」就不相信
    private static final double kMaxReadRadPerSec = 1.5 * ModuleConstants.kServoMaxRadPerSec;   // 單位 rad/s
    private static final double kReadMarginRad = Math.toRadians(5.0);                           // 單位 rad

    // =====================================================================
    // 2. 欄位：狀態
    // =====================================================================

    // 2-1 角度
    private double offsetRad;              // 單位 rad，範圍 0 ~ 2π：目前使用中的 offset
    private boolean offsetSaved;           // true = offset 來自 Saved Preferences
    private double cachedAngleRad = 0.0;   // 單位 rad，範圍 -π ~ π：update() 讀到的角度
    private double lastRawRad = 0.0;       // 單位 rad，範圍 0 ~ 2π：上一筆可信的原始角度
    private double lastTargetRad = 0.0;    // 單位 rad：最後一次的目標輪向（optimize 後）
    private boolean driveFlipped = false;  // true = 目前用「輪子轉另一邊、馬達反轉」
    private long angleNanos = 0;           // 單位 ns：上一筆可信角度的讀取時間，0 = 還沒讀過
    private long lastTurnNanos = 0;        // 單位 ns：上一次算轉向時，那個角度的讀取時間

    // 2-2 硬體寫入快取（最後一次實際寫入硬體的值）
    private double lastDrivePower = 0.0;
    private double lastTurnPower = 0.0;
    private long lastDriveWriteNanos = 0;   // 單位 ns
    private long lastTurnWriteNanos = 0;    // 單位 ns
    private DcMotor.ZeroPowerBehavior lastZeroPowerBehavior = null;   // null = 還沒寫過

    // =====================================================================
    // 3. 建構子
    // =====================================================================

    public SwerveModule(HardwareMap hardwareMap, PodConfig config) {
        // 3-1 設定
        this.config = config;
        turnPidf = config.turnPidf;

        // 3-2 取得硬體並設定方向
        driveMotor = hardwareMap.get(DcMotor.class, config.driveMotorName);
        turnServo = hardwareMap.get(CRServo.class, config.turnServoName);
        turnEncoder = hardwareMap.get(AnalogInput.class, config.turnEncoderName);
        setDriveReversed(config.driveMotorReversed);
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

        // 3-5 先讀一次角度，讓快取一開始就有值
        update();
    }

    // =====================================================================
    // 4. 感測器讀取
    // =====================================================================

    /**
     * 讀一次編碼器並更新角度快取；每個 loop 呼叫一次，要在控制輸出之前
     * ! 類比編碼器經過 0°/360° 接縫時，電壓從 3.2 V 掉回 0 V 的途中會讀到亂跳的角度，
     * ! 直接拿去算會讓伺服突然反推；伺服不可能轉那麼快的讀數就不用，沿用上一筆
     * * 容許範圍會隨時間變大，所以角度真的變了（例如重新接線）最多約 0.25 s 就會接受
     */
    public void update() {
        double rawRad = voltsToRawAngleRad(turnEncoder.getVoltage());
        long nowNanos = nanoClock.getAsLong();
        double maxChangeRad = kReadMarginRad + kMaxReadRadPerSec * (nowNanos - angleNanos) / 1e9;
        // * 不更新 angleNanos：下一筆好讀數算轉速時，用的才是真正經過的時間
        if (angleNanos != 0 && Math.abs(SwerveMath.angleWrapRad(rawRad - lastRawRad)) > maxChangeRad) return;
        lastRawRad = rawRad;
        cachedAngleRad = rawToModuleAngleRad(rawRad);
        angleNanos = nowNanos;
    }

    /**
     * 目前輪向 (rad，-π ~ π，0 = 正前方，逆時針為正)：最近一次 update() 的快取值
     * ! 不會重新讀硬體；loop 裡沒呼叫 update() 的話，這個值不會更新
     */
    public double getAngleRad() {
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
        boolean ok = offsetPrefs.edit().putFloat(config.offsetPrefKey, (float) newOffsetRad).commit();
        if (ok) {
            offsetRad = newOffsetRad;
            offsetSaved = true;
        }
        return ok;
    }

    /** 刪除這顆 pod 的存檔，改回 Constants 備用值 */
    public void clearSavedOffset() {
        offsetPrefs.edit().remove(config.offsetPrefKey).commit();
        loadOffset();
    }

    /** 讀取 offset：Saved Preferences 有值就用存檔，沒有就用 Constants 備用值 */
    private void loadOffset() {
        offsetSaved = offsetPrefs.contains(config.offsetPrefKey);
        // ! deg → rad 只在這裡換算一次
        offsetRad = offsetSaved
                ? offsetPrefs.getFloat(config.offsetPrefKey, 0f)
                : Math.toRadians(config.fallbackOffsetDeg);
    }

    // =====================================================================
    // 6. 控制輸出
    // =====================================================================

    /**
     * 設定模組目標：速度 (m/s) + 角度（SwerveSubsystem 用）
     *
     * @param speedMps     目標輪速 (m/s)
     * @param angleRad     目標輪向 (rad，0 = 正前方，逆時針為正)
     * @param voltageScale 標稱電壓 / 補償電壓（關補償時為 1）
     * @param driveScale   四輪共用的對準降速倍率，範圍 0 ~ 1
     * @param groundMps    輪子沿目前輪向的實際速度 (m/s)，給收油煞車用；不知道就傳 0（不介入）
     * @param flip         true = 這一圈改用輪子的另一邊（見 shouldFlip；四顆由 SwerveSubsystem 一起決定）
     */
    void setDesiredState(double speedMps, double angleRad, double voltageScale, double driveScale,
                         double groundMps, boolean flip) {
        // 6-1 速度太小就停止，避免輪子亂轉
        if (Math.abs(speedMps) < ModuleConstants.kMinDriveSpeedMps) {
            stop();
            return;
        }

        // 6-2 速度 → 12 V 下的功率（前饋 kS·sign(v) + kV·v）→ 電壓補償 → 四輪共用降速
        // * 奇函數：optimize 把速度翻正負號時，功率也只翻正負號
        double power12 = driveKsPower * Math.signum(speedMps) + driveKvPowerPerMps * speedMps;
        applyState(power12 * voltageScale * driveScale, angleRad, false,
                speedMps, groundMps, flip);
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
        // * Pedro 自己處理煞車（Foresight 的 brake 係數），這裡不介入，所以實際速度傳 0
        applyState(power, angleRad, ignoreAngle, 0.0, 0.0, shouldFlip(getSideErrorRad(angleRad), 0.0));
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
        setDrivePower(SwerveMath.clamp(power, -1.0, 1.0));
        setTurnPower(0);
        turnController.reset();
    }

    /** 轉向伺服直接給功率、不跑 PID（SwerveTuner 的掃描測試用） */
    public void runTurnOpenLoop(double power) {
        setDrivePower(0);
        setTurnPower(SwerveMath.clamp(power, -1.0, 1.0));
        turnController.reset();
    }

    /** 即時更換轉向增益（調參用），並清掉控制器的歷史資料 */
    public void setTurnPidf(PidfGains gains) {
        turnPidf = gains;
        turnController.reset();
    }

    /** 即時更換驅動馬達方向（調參用）；! 會先停車，不能邊跑邊反轉 */
    public void setDriveReversed(boolean reversed) {
        stop();
        driveReversed = reversed;
        driveMotor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    }

    /** true = 驅動馬達現在設成反轉 */
    public boolean isDriveReversed() {
        return driveReversed;
    }

    /** 即時更換驅動前饋（調參用；請呼叫 SwerveSubsystem 的同名方法，四顆與可達速度才會一致） */
    void setDriveFeedforward(double ksPower, double kvPowerPerMps) {
        driveKsPower = ksPower;
        driveKvPowerPerMps = kvPowerPerMps;
    }

    /** 即時更換轉向伺服的「全速功率」（調參用，意思見 Constants 1-3-3） */
    public void setServoFullSpeedPower(double power) {
        turnController.setServoFullSpeedPower(power);
        turnController.reset();
    }

    /** 目前的轉向增益 */
    public PidfGains getTurnPidf() {
        return turnPidf;
    }

    /** 最後一次寫入轉向伺服的功率 (-1 ~ 1) */
    public double getLastTurnPower() {
        return lastTurnPower;
    }

    /** 最後一次寫入驅動馬達的功率 (-1 ~ 1)；正 = 往輪子的前端滾 */
    public double getLastDrivePower() {
        return lastDrivePower;
    }

    /** true = 轉向推很久都不動，正在休息（檢查齒輪、線、伺服） */
    public boolean isTurnStalled() {
        return turnController.isStalled();
    }

    /** 停止驅動與轉向 */
    public void stop() {
        setDrivePower(0);
        setTurnPower(0);
        turnController.reset();
    }

    /** 設定驅動馬達的零功率行為（BRAKE / FLOAT）；設定沒變就不寫入硬體 */
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        // * Pedro 的 Swerve.drive() 每個 loop 都會呼叫這裡，所以要擋重複寫入
        if (behavior == lastZeroPowerBehavior) return;
        driveMotor.setZeroPowerBehavior(behavior);
        lastZeroPowerBehavior = behavior;
    }

    /**
     * 共用輸出流程：最佳化 → 收油煞車 → 轉向 → 驅動功率
     * 對準降速由呼叫端先乘進 power（SwerveSubsystem.alignmentScale 的平方根；Pedro：四輪平均 |cos|）
     *
     * @param targetMps 目標輪速 (m/s)，正負號跟 power 一致；只給收油煞車比較用
     * @param groundMps 輪子沿目前輪向的實際速度 (m/s)
     * @param flip      true = 這一圈改用輪子的另一邊
     */
    private void applyState(double power, double angleRad, boolean ignoreAngle,
                            double targetMps, double groundMps, boolean flip) {
        // 6-3 最佳化：選好要用輪子的哪一邊（另一邊 = 目標轉 180° + 馬達反轉），少轉一點
        if (flip) driveFlipped = !driveFlipped;
        double targetRad = SwerveMath.angleWrapRad(driveFlipped ? angleRad + Math.PI : angleRad);
        if (driveFlipped) {
            power = -power;
            targetMps = -targetMps;
        }
        lastTargetRad = targetRad;

        // 6-4 收油煞車：車子還在往同方向跑，而且比目標快 → 這圈給 0（BRAKE）
        // ! 反向的功率本來就會煞車，不用處理；目標與實際反向時 targetMps × groundMps < 0
        if (targetMps * groundMps > 0
                && Math.abs(groundMps) > Math.abs(targetMps) + ModuleConstants.kBrakeAssistMps) {
            power = 0.0;
        }

        // 6-5 轉向伺服輸出
        // * 先寫伺服再寫馬達：每個寫入都要等 Hub 回覆，轉向最需要即時
        if (ignoreAngle) {
            setTurnPower(0);
            turnController.reset();
        } else {
            setTurnPower(calculateTurn(cachedAngleRad, targetRad));
        }

        // 6-6 驅動馬達輸出
        setDrivePower(SwerveMath.clamp(power, -1.0, 1.0));
    }

    // =====================================================================
    // 7. Telemetry / 除錯
    // =====================================================================

    /** pod 代號，例如 "FL" */
    public String getName() {
        return config.podName;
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

    /** 輪向誤差 (rad，-π ~ π)：上一次目標輪向（optimize 後）− 目前輪向 */
    public double getAngleErrorRad() {
        return SwerveMath.angleWrapRad(lastTargetRad - cachedAngleRad);
    }

    // =====================================================================
    // 8. 內部計算
    // =====================================================================

    /** 沿用目前這一邊的話，輪子還要轉多少 (rad，-π ~ π) */
    double getSideErrorRad(double angleRad) {
        return SwerveMath.angleWrapRad((driveFlipped ? angleRad + Math.PI : angleRad) - cachedAngleRad);
    }

    /**
     * 要不要改用輪子的另一邊：誤差超過 90° + 遲滯才換，剛好 90° 時才不會來回換邊
     * * 輪子滾得越快遲滯越大（15° → 半速以上 60°）：高速翻面要先煞停再反轉，比多轉幾十度還慢
     *
     * @param sideErrorRad 沿用目前這一邊要轉的角度 (rad)
     * @param groundMps    輪子沿目前輪向的實際速度 (m/s)；0 = 固定用 15°（自轉中、Pedro）
     */
    static boolean shouldFlip(double sideErrorRad, double groundMps) {
        double rollRatio = Math.min(1.0, 2.0 * Math.abs(groundMps) / DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        return Math.abs(sideErrorRad)
                > Math.PI / 2.0 + ModuleConstants.kFlipHysteresisRad * (1.0 + 3.0 * rollRatio);
    }

    /** 電壓 (V) → 原始角度 (rad, 0 ~ 2π)；超出量測範圍一點點時夾住 */
    private double voltsToRawAngleRad(double volts) {
        double fraction = (volts - config.analogMinVolts) / (config.analogMaxVolts - config.analogMinVolts);
        return SwerveMath.clamp(fraction, 0.0, 1.0) * 2.0 * Math.PI;
    }

    /** 原始角度 (rad) → 扣 offset → 方向 → 包到 -π ~ π */
    private double rawToModuleAngleRad(double rawRad) {
        double angle = rawRad - offsetRad;
        return SwerveMath.angleWrapRad(config.turnServoReversed ? -angle : angle);   // 編碼器方向跟著轉向伺服
    }

    /**
     * 算轉向伺服功率 (-1 ~ 1)
     * * 間隔用「兩次讀角度」的時間差，不用計算的時間：前面幾顆寫入花的時間每圈不同，會讓算出的轉速亂跳
     */
    private double calculateTurn(double currentRad, double targetRad) {
        double dtSec = (angleNanos - lastTurnNanos) / 1e9;
        lastTurnNanos = angleNanos;
        return turnController.calculate(targetRad, currentRad, dtSec, turnPidf);
    }

    /** 驅動馬達寫入（經過寫入快取，見 shouldWrite） */
    private void setDrivePower(double power) {
        if (shouldWrite(power, lastDrivePower, lastDriveWriteNanos)) {
            driveMotor.setPower(power);
            lastDrivePower = power;
            lastDriveWriteNanos = nanoClock.getAsLong();
        }
    }

    /** 轉向伺服寫入（經過寫入快取，見 shouldWrite） */
    private void setTurnPower(double power) {
        if (shouldWrite(power, lastTurnPower, lastTurnWriteNanos)) {
            turnServo.setPower(power);
            lastTurnPower = power;
            lastTurnWriteNanos = nanoClock.getAsLong();
        }
    }

    /**
     * 寫入快取：以下任一成立才寫
     *   - 跟上次寫入的差距超過容許值
     *   - 要改成 0（確保能停下來）
     *   - 太久沒寫（補寫一次，防止上一筆命令遺失）
     */
    private boolean shouldWrite(double power, double lastPower, long lastWriteNanos) {
        return Math.abs(power - lastPower) > ModuleConstants.kPowerCachingTolerance
                || (power == 0 && lastPower != 0)
                || (nanoClock.getAsLong() - lastWriteNanos) / 1e9 > refreshSec;
    }
}
