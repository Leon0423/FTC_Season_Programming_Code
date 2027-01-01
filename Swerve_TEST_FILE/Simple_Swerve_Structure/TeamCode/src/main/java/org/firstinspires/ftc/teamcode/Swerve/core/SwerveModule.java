package org.firstinspires.ftc.teamcode.Swerve.core;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.robot.config.RobotConfig;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PodConfig;

import java.util.HashMap;
import java.util.Map;
import java.util.function.LongSupplier;

/**
 * 單顆 Swerve 模組
 * ! 誰負責呼叫：SwerveSubsystem.periodic()、SwerveModulePod.getAngle()、Test_2 的 loop
 * ! REV Hub 的馬達驅動：功率跟車子同方向、但比目前車速低時，只會「滑行」不會煞車；
 * ! 功率 0（BRAKE）或反向才有煞車力。所以搖桿收一半、自動減速時，車子會一直滑
 */
public class SwerveModule {

    // =====================================================================
    // 1. 欄位：硬體與設定
    // =====================================================================

    // 1-1 硬體
    private final DcMotor driveMotor;
    private final CRServo turnServo;         // 轉向伺服
    private final AnalogInput turnEncoder;   // 轉向絕對編碼器

    // 1-2 設定
    private final PodConfig config;                // 這顆 pod 的名稱、方向、電壓範圍
    private final SharedPreferences offsetPrefs;

    // 1-3 轉向控制
    private PidfGains turnPidf;
    private final TurnController turnController = new TurnController();
    private boolean driveReversed;           // 驅動馬達反轉
    private boolean servoReversed;
    private double analogMinVolts;           // 編碼器最低電壓
    private double analogMaxVolts;           // 編碼器最高電壓
    private double turnHalfSpeedPower;
    private double driveKsPower = DriveConstants.kDriveKsPower;
    private double driveKvPowerPerMps = DriveConstants.kDriveKvPowerPerMps;
    private double maxDrivePower = 1.0;      // 往前（輪向）最多給多少，範圍 0 ~ 1
    private double maxReversePower = 1.0;    // 往後最多給多少，範圍 0 ~ 1
    private double spinPower = 0.0;          // 推估的輪速，換算成功率

    // 1-4 時鐘（單位 ns）：實車用系統時間，DesktopSim 會換成模擬時間
    public static LongSupplier nanoClock = System::nanoTime;

    // 1-5 補寫週期：每顆錯開一點，避免全部擠在同一圈
    private static int createdCount = 0;
    private final double refreshSec =
            ModuleConstants.kPowerRefreshSec * (1.0 + 0.1 * (createdCount++ % 4));

    // 1-6 壞讀數判斷（鎖死，不調）：角度變化超過「伺服最快轉速 × 1.5 × 時間 + 5°」就不相信
    private static final double kMaxReadRadPerSec = 1.5 * ModuleConstants.kServoMaxRadPerSec;
    private static final double kReadMarginRad = Math.toRadians(5.0);

    // 1-7 限制電流時反向至少留這麼多（鎖死，不調）
    // ! 給 0 在 FLOAT 下是滑行，會完全沒有煞車
    private static final double kMinBrakePower = 0.05;

    // =====================================================================
    // 2. 欄位：狀態
    // =====================================================================

    // 2-1 角度
    private double offsetRad;              // 單位 rad，範圍 0 ~ 2π：目前使用中的 offset
    private boolean offsetSaved;           // true = offset 來自 Saved Preferences
    private double cachedAngleRad = 0.0;   // 單位 rad，範圍 -π ~ π：update() 讀到的角度
    private double lastRawRad = 0.0;       // 單位 rad，範圍 0 ~ 2π：上一筆可信的原始角度
    private double lastTargetRad = 0.0;
    private boolean driveFlipped = false;  // true = 目前用「輪子轉另一邊、馬達反轉」
    private long angleNanos = 0;           // 上一筆可信角度的讀取時間
    private long lastTurnNanos = 0;        // 上一次算轉向時
    private double previousRawRad = 0.0;   // 單位 rad，範圍 0 ~ 2π：上一圈讀到的原始角度（不管可不可信）
    private long previousNanos = 0;        // 上一圈的讀取時間

    // 2-2 硬體寫入快取（最後一次實際寫入硬體的值）
    private double lastDrivePower = 0.0;
    private double lastTurnPower = 0.0;
    private long lastDriveWriteNanos = 0;
    private long lastTurnWriteNanos = 0;
    private DcMotor.ZeroPowerBehavior lastZeroPowerBehavior = null;   // null = 還沒寫過

    // =====================================================================
    // 3. 建構子
    // =====================================================================

    public SwerveModule(HardwareMap hardwareMap, PodConfig config) {
        // 3-1 設定
        RobotConfig.requireSelected();   // ! 不知道是哪一台車就不動硬體
        this.config = config;
        turnPidf = config.turnPidf;
        analogMinVolts = config.analogMinVolts;
        analogMaxVolts = config.analogMaxVolts;
        turnHalfSpeedPower = config.turnHalfSpeedPower;

        // 3-2 取得硬體並設定方向
        driveMotor = hardwareMap.get(DcMotor.class, config.driveMotorName);
        turnServo = hardwareMap.get(CRServo.class, config.turnServoName);
        turnEncoder = hardwareMap.get(AnalogInput.class, config.turnEncoderName);
        setDriveReversed(config.driveMotorReversed);
        setServoReversed(config.turnServoReversed);

        // 3-3 讀取零點 offset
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
     * 讀一次編碼器並更新角度快取
     * ! 類比編碼器經過 0°/360° 接縫時，電壓從 3.2 V 掉回 0 V 的途中會讀到亂跳的角度，
     * ! 直接拿去算會讓伺服突然反推；伺服不可能轉那麼快的讀數就不用，沿用上一筆
     * ! 範圍變大後，亂跳的讀數也可能剛好落在裡面（會差到 50°），所以丟掉過之後，要連續兩圈讀到差不多的才相信
     */
    public void update() {
        double rawRad = voltsToRawAngleRad(turnEncoder.getVoltage());
        long nowNanos = nanoClock.getAsLong();
        boolean trusted = angleNanos == 0 || (isReachable(rawRad, lastRawRad, nowNanos - angleNanos)
                && isReachable(rawRad, previousRawRad, nowNanos - previousNanos));
        previousRawRad = rawRad;
        previousNanos = nowNanos;
        if (!trusted) return;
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
     * ! 直接讀硬體，只給校正畫面用
     */
    public double getRawAngleRad() {
        return voltsToRawAngleRad(turnEncoder.getVoltage());
    }

    /** 編碼器現在的電壓 (V)；! 直接讀硬體，只給校正畫面用 */
    public double getEncoderVolts() {
        return turnEncoder.getVoltage();
    }

    // =====================================================================
    // 5. 零點 offset
    // =====================================================================

    /** 目前使用中的 offset (rad, 0 ~ 2π) */
    public double getOffsetRad() {
        return offsetRad;
    }

    /** true = offset 來自 Saved Preferences */
    public boolean isOffsetSaved() {
        return offsetSaved;
    }

    /** 把「目前輪子方向」存成零點（輪子要先擺正朝前） */
    public boolean saveCurrentAsOffset() {
        // 5-1 用原始角度（還沒扣 offset）當新的 offset，單位 rad
        double newOffsetRad = getRawAngleRad();

        // 5-2 寫入 Control Hub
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

    /** 設定模組目標：速度 (m/s) + 角度 */
    void setDesiredState(double speedMps, double angleRad, double voltageScale, double driveScale,
                         double groundMps, boolean flip, boolean smallTurnDeadband) {
        // 6-1 速度太小就停止，避免輪子亂轉
        if (Math.abs(speedMps) < ModuleConstants.kMinDriveSpeedMps) {
            stop();
            return;
        }

        // 6-2 速度 → 12 V 下的功率→ 電壓補償 → 四輪共用降速
        double power12 = driveKsPower * Math.signum(speedMps) + driveKvPowerPerMps * speedMps;
        applyState(power12 * voltageScale * driveScale, angleRad, false,
                speedMps, groundMps, flip, smallTurnDeadband);
    }

    /** 以功率設定模組目標 */
    public void setDesiredPower(double angleRad, double power, boolean ignoreAngle) {
        applyState(power, angleRad, ignoreAngle, 0.0, 0.0, shouldFlip(getSideErrorRad(angleRad), 0.0), false);
    }

    /**
     * 只轉向、不驅動，直接追目標角度（PIDF 調參用）
     * ! 不做 optimize（不會翻 180°），目標角度就是輪子實際要轉到的角度
     */
    public void runTurnOnly(double targetRad) {
        lastTargetRad = targetRad;
        setDrivePower(0);
        setTurnPower(calculateTurn(cachedAngleRad, targetRad, false));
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

    /** 轉向伺服直接給功率、不跑 PID */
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

    /** 即時更換轉向伺服方向（調參用）；! 會先停車 */
    public void setServoReversed(boolean reversed) {
        stop();
        servoReversed = reversed;
        turnServo.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        cachedAngleRad = rawToModuleAngleRad(lastRawRad);
    }

    /** true = 轉向伺服現在設成反轉 */
    public boolean isServoReversed() {
        return servoReversed;
    }

    /** 即時更換編碼器的電壓範圍 (V)（調參用）；! 會先停車，換完零點要重存 */
    public void setAnalogRange(double minVolts, double maxVolts) {
        stop();
        analogMinVolts = minVolts;
        analogMaxVolts = maxVolts;
        angleNanos = 0;
        update();
    }

    public double getAnalogMinVolts() {
        return analogMinVolts;
    }

    public double getAnalogMaxVolts() {
        return analogMaxVolts;
    }

    /** 即時更換驅動前饋 */
    void setDriveFeedforward(double ksPower, double kvPowerPerMps) {
        driveKsPower = ksPower;
        driveKvPowerPerMps = kvPowerPerMps;
    }

    /** 即時更換這顆的半速功率 */
    public void setTurnHalfSpeedPower(double power) {
        turnHalfSpeedPower = power;
        turnController.reset();
    }

    public double getTurnHalfSpeedPower() {
        return turnHalfSpeedPower;
    }

    public PidfGains getTurnPidf() {
        return turnPidf;
    }

    /** 最後一次寫入轉向伺服的功率 (-1 ~ 1) */
    public double getLastTurnPower() {
        return lastTurnPower;
    }

    /** 最後一次寫入驅動馬達的功率 (-1 ~ 1) */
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

    /** 設定驅動馬達的零功率行為 */
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        if (behavior == lastZeroPowerBehavior) return;
        driveMotor.setZeroPowerBehavior(behavior);
        lastZeroPowerBehavior = behavior;
    }

    /** 共用輸出流程：最佳化 → 收油煞車 → 轉向 → 驅動功率 */
    private void applyState(double power, double angleRad, boolean ignoreAngle,
                            double targetMps, double groundMps, boolean flip, boolean smallTurnDeadband) {
        // 6-3 最佳化：選好要用輪子的哪一邊，少轉一點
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
        if (ignoreAngle) {
            setTurnPower(0);
            turnController.reset();
        } else {
            setTurnPower(calculateTurn(cachedAngleRad, targetRad, smallTurnDeadband));
        }

        // 6-6 驅動馬達輸出
        setDrivePower(SwerveMath.clamp(power, -1.0, 1.0));
    }

    // =====================================================================
    // 7. Telemetry / 除錯
    // =====================================================================

    public String getName() {
        return config.podName;
    }

    /** 除錯資料，角度一律轉成 deg */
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

    /** 要不要改用輪子的另一邊：誤差超過 90° + 遲滯才換，剛好 90° 時才不會來回換邊 */
    static boolean shouldFlip(double sideErrorRad, double groundMps) {
        double rollRatio = Math.min(1.0, 2.0 * Math.abs(groundMps) / DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        return Math.abs(sideErrorRad)
                > Math.PI / 2.0 + ModuleConstants.kFlipHysteresisRad * (1.0 + 3.0 * rollRatio);
    }

    /** true = 伺服在這段時間 (ns) 內有可能從 fromRad 轉到 rawRad */
    private static boolean isReachable(double rawRad, double fromRad, long elapsedNanos) {
        return Math.abs(SwerveMath.angleWrapRad(rawRad - fromRad)) <= kReadMarginRad + kMaxReadRadPerSec * elapsedNanos / 1e9;
    }

    /** 電壓 (V) → 原始角度 (rad, 0 ~ 2π) */
    private double voltsToRawAngleRad(double volts) {
        double fraction = (volts - analogMinVolts) / (analogMaxVolts - analogMinVolts);
        return SwerveMath.clamp(fraction, 0.0, 1.0) * 2.0 * Math.PI;
    }

    /** 原始角度 (rad) → 扣 offset → 方向 → 包到 -π ~ π */
    private double rawToModuleAngleRad(double rawRad) {
        double angle = rawRad - offsetRad;
        return SwerveMath.angleWrapRad(servoReversed ? -angle : angle);   // 編碼器方向跟著轉向伺服
    }

    /** 算轉向伺服功率 (-1 ~ 1) */
    private double calculateTurn(double currentRad, double targetRad, boolean smallDeadband) {
        double dtSec = (angleNanos - lastTurnNanos) / 1e9;
        lastTurnNanos = angleNanos;
        return turnController.calculate(targetRad, currentRad, dtSec, turnPidf, turnHalfSpeedPower, smallDeadband);
    }

    /**
     * 限制驅動馬達的電流（調參用）：電流跟「給的電壓 − 馬達轉動自己產生的電壓」成正比，所以限制電壓差就好
     * maxPushPower：電壓差上限，換算成 12 V 的功率；groundMps：輪子沿輪向的車速 (m/s)
     */
    void limitDriveCurrent(double maxPushPower, double groundMps, double batteryVolts) {
        double perVolt = DriveConstants.kNominalVoltageVolts / batteryVolts;
        double spinPower = groundMps / DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
        maxDrivePower = SwerveMath.clamp((maxPushPower + spinPower) * perVolt, kMinBrakePower, 1.0);
        maxReversePower = SwerveMath.clamp((maxPushPower - spinPower) * perVolt, kMinBrakePower, 1.0);
    }

    /**
     * 起步柔和（手動用）：只壓剛起步那一下的電流，約 0.5 s 後自動放滿，推人、頂牆時還是有全力
     * * 轉速用「給過的功率」推估，不看里程計：Pinpoint 壞掉時才不會變沒力
     */
    void limitStartCurrent(double maxPushPower, double dtSec) {
        spinPower += (lastDrivePower - spinPower) * SwerveMath.clamp(dtSec / OIConstants.kDriveLagSec, 0.0, 1.0);
        limitDriveCurrent(maxPushPower, spinPower * DriveConstants.kPhysicalMaxSpeedMetersPerSecond, DriveConstants.kNominalVoltageVolts);
    }

    /** 驅動馬達寫入 */
    private void setDrivePower(double power) {
        power = SwerveMath.clamp(power, -maxReversePower, maxDrivePower);
        if (shouldWrite(power, lastDrivePower, lastDriveWriteNanos)) {
            driveMotor.setPower(power);
            lastDrivePower = power;
            lastDriveWriteNanos = nanoClock.getAsLong();
        }
    }

    /** 轉向伺服寫入 */
    private void setTurnPower(double power) {
        if (shouldWrite(power, lastTurnPower, lastTurnWriteNanos)) {
            turnServo.setPower(power);
            lastTurnPower = power;
            lastTurnWriteNanos = nanoClock.getAsLong();
        }
    }

    /** 寫入快取：以下任一成立才寫 */
    private boolean shouldWrite(double power, double lastPower, long lastWriteNanos) {
        return Math.abs(power - lastPower) > ModuleConstants.kPowerCachingTolerance
                || (power == 0 && lastPower != 0)
                || (nanoClock.getAsLong() - lastWriteNanos) / 1e9 > refreshSec;
    }
}
