package org.firstinspires.ftc.teamcode.Swerve.core;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;

/**
 * Swerve 底盤：四顆 SwerveModule + Pinpoint（位置、朝向、速度）
 * * 朝向可以改用 Control Hub 的 IMU：GyroConstants 3-1-1 的 kUseControlHubImu
 *
 * 用法（每圈照這個順序，各一次）：
 *   swerve.periodic();      // 讀感測器
 *   swerve.drive(...);      // 開車；不開車就呼叫 swerve.stopModules()
 *   ! 同一個 OpMode 只能建一個，不要在別的機構裡再 new 一次
 *
 * 起始位置（建構子 2-5）：
 *   Auto 剛結束（kAutoPoseValidSec 內）→ 從 Auto 結束的位置開始；否則 → TeleOpStartConstants
 *
 * 輸出流程（drive）：
 *   場地速度 → 車身速度 → 四顆輪子的方向與速度 → 超過極速就等比例縮小
 *   → 輪子沒對準就降速 → 決定要不要翻面 → 交給 SwerveModule 換成功率
 *
 * Pinpoint 讀取失敗（線鬆、I2C 錯誤）：
 *   ! 讀失敗時 driver 會回傳位置 0、朝向 0、速度 0，不能直接採用
 *   * 做法：狀態不對就沿用上一圈的資料；連續太久 isPoseLost() = true，速度當成 0，自動要停車
 *   * 斷電重開的 Pinpoint 會從 0 重新算：接回來時自動換回斷線前的位置與朝向，再請駕駛按 A 確認
 *   ! 里程輪線掉了（狀態 FAULT_X / Y_POD…）朝向還能用，但位置不會動，所以也算 isPoseLost()
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 感測器讀取與位置
 *   4. 控制輸出
 *   5. Telemetry
 *   6. 內部計算
 *   7. Auto → TeleOp 位置交接
 *   8. 內部類別：HubHeading（Control Hub IMU 的朝向）
 */
public class SwerveSubsystem {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 模組（順序 FL, FR, BL, BR，跟 kWheelXMeters 一致）
    private final SwerveModule[] modules = new SwerveModule[4];

    // 1-2 感測器
    private final GoBildaPinpointDriver pinpoint;
    private final HubHeading hubHeading;   // null = 沒有選用 Control Hub 的 IMU
    private final VoltageSensor voltageSensor;

    // 1-3 這個 loop 讀到的值（periodic() 更新）
    private double heading = 0.0;    // 單位 rad，範圍 -π ~ π
    private double poseX = 0.0;      // 單位 m，場地座標 x
    private double poseY = 0.0;      // 單位 m，場地座標 y
    private double velXMps = 0.0;    // 單位 m/s，場地座標
    private double velYMps = 0.0;    // 單位 m/s，場地座標
    private double velOmegaRadPerSec = 0.0;   // 單位 rad/s，逆時針為正
    private double batteryVolts;     // 單位 V

    // 1-3-1 讀取計時（單位 ns）
    private long lastVoltageNanos;   // 上一次讀電壓
    private long lastGoodPoseNanos;  // 上一次確定知道車子在哪裡
    private boolean lastPoseOk = true;   // true = 上一圈的位置可以相信
    private boolean poseBroken;          // true = 上次設定位置之後斷線過，就算接回來位置也不對
    private boolean headingBroken;       // true = 同上，而且斷線期間連朝向都讀不到（只掉里程輪線時朝向仍然是對的）
    private boolean unreadable;          // true = 上一圈完全讀不到 Pinpoint（連朝向都沒有）
    private boolean sawCalibrating;      // true = 讀不到的期間看過「校正中」，表示 Pinpoint 重開機了
    private double xPodOffsetMm = GyroConstants.kPinpointXPodOffsetMm;   // 單位 mm，調參時用 setPodOffsetsMm() 改
    private double yPodOffsetMm = GyroConstants.kPinpointYPodOffsetMm;   // 單位 mm
    private static final double kRebootedMeters = 0.05;              // 單位 m：重接後讀到的位置離 0 這麼近 = 重開機了（鎖死，不調）
    private static final double kRebootedRad = Math.toRadians(6.0);  // 單位 rad：同上，朝向

    // 1-4 設定與狀態
    private boolean voltageCompensation = DriveConstants.kAutoVoltageCompensation;   // TeleOp 用 setVoltageCompensation() 改
    private double driveKsPower = DriveConstants.kDriveKsPower;               // 單位 power，調參時用 setDriveFeedforward() 改
    private double driveKvPowerPerMps = DriveConstants.kDriveKvPowerPerMps;   // 單位 power / (m/s)
    private boolean startPoseFromAuto;   // true = 建構子接續 Auto 結束的位置
    private double lastDriveScale = 1.0; // 上一次的輪子對準程度（telemetry、自寫自動 起步用）

    // 1-5 drive() 每圈重複使用的陣列（順序 FL, FR, BL, BR；不配置新物件，loop 才快）
    private final double[] targetMps = new double[4];      // 單位 m/s：目標輪速
    private final double[] targetRad = new double[4];      // 單位 rad：目標輪向
    private final double[] sideErrorRad = new double[4];   // 單位 rad：沿用目前這一邊還要轉多少
    private final double[] groundMps = new double[4];      // 單位 m/s：沿輪向的實際速度
    private static final double kSameTurnRad = Math.toRadians(8.0);   // 單位 rad：跟平均差不到 8° 就一起決定翻面（鎖死，不調）

    // 1-6 Auto → TeleOp 位置交接（見第 7 區）
    private static Pose2d savedPose = null;   // null = 沒有存值
    // ! 不能用日期時間來算：Control Hub 連上 Driver Station 時會改時間
    private static long savedAtNanos = 0L;    // 單位 ns：存值的時間

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public SwerveSubsystem(HardwareMap hardwareMap) {
        // 2-1 Bulk read 自動快取，減少讀取時間（繼承 OpObject 的 OpMode 開跑後會改成每圈清一次）
        enableBulkRead(hardwareMap);

        // 2-2 建立四顆模組
        for (int i = 0; i < 4; i++) {
            modules[i] = new SwerveModule(hardwareMap, DriveConstants.kAllPods[i]);
        }

        // 2-3 Pinpoint：輪型、pod offset、方向（GyroConstants，跟 Pedro 共用）
        // * 不呼叫 resetPosAndIMU()：Pinpoint 上電時會自己校正 IMU，位置由 2-5 直接設定
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, GyroConstants.kPinpointName);
        configurePinpoint();
        hubHeading = HubHeading.createIfEnabled(hardwareMap);

        // 2-4 電壓感測器（跟 Pedro 一樣取第一個），先讀一次
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        batteryVolts = DriveConstants.kNominalVoltageVolts;
        readBatteryVolts();

        lastGoodPoseNanos = SwerveModule.nanoClock.getAsLong();

        // 2-5 起始位置：Auto 存的位置沒過期就用它，否則用 TeleOp 起始位置
        // * 這裡只讀、不清掉：按錯 OpMode 或重按 INIT 都不會弄丟，過期才失效
        Pose2d autoEndPose = TeleOpStartConstants.kUseAutoEndPose
                ? getSavedPose() : null;
        startPoseFromAuto = autoEndPose != null;
        if (startPoseFromAuto) {
            resetOdometry(autoEndPose);
        } else {
            // in / deg → m / rad 只在這裡換算一次
            resetOdometry(new Pose2d(
                    DistanceUnit.INCH.toMeters(TeleOpStartConstants.kStartXInches),
                    DistanceUnit.INCH.toMeters(TeleOpStartConstants.kStartYInches),
                    Math.toRadians(TeleOpStartConstants.kStartHeadingDeg)));
        }
    }

    // =====================================================================
    // 3. 感測器讀取與位置
    // =====================================================================

    /** 每個 loop 呼叫一次，要在 drive 之前：讀 Pinpoint、Hub IMU（有選才讀）、電池電壓、四顆轉向編碼器 */
    public void periodic() {
        // 3-0 選用 Control Hub IMU 時，朝向從這裡來
        // ! 要在 Pinpoint 之前：Pinpoint 重開機時（restoreAfterReboot）要拿這一圈的朝向寫回去
        if (hubHeading != null && hubHeading.update()) heading = hubHeading.getHeadingRad();

        // 3-1 Pinpoint 完整讀取（位置 + 朝向 + 速度，一次 I2C 全部讀完）
        pinpoint.update();
        updatePoseFromPinpoint();
        poseBroken |= isPoseLost();
        headingBroken |= !isHeadingReadable();

        // 3-2 電池電壓：每 kVoltageReadSec 讀一次（電壓沒有 bulk 快取，每讀一次就是一個 Hub 命令）
        if ((SwerveModule.nanoClock.getAsLong() - lastVoltageNanos) / 1e9 > DriveConstants.kVoltageReadSec) {
            readBatteryVolts();
        }

        // 3-3 每顆模組讀一次轉向編碼器，這個 loop 的控制都用這次的快取
        // * 放最後才讀：上面的 I2C 要等好幾 ms，先讀的話轉向就是拿舊角度在控制
        for (SwerveModule module : modules) {
            module.update();
        }
    }

    /**
     * 採用這一圈的 Pinpoint 資料；讀取失敗就沿用上一圈的
     * ! 里程輪沒偵測到（FAULT_X / Y_POD）時不可直接 return：朝向仍然有效，手動的場地視角還能用
     */
    private void updatePoseFromPinpoint() {
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        if (status == GoBildaPinpointDriver.DeviceStatus.NOT_READY
                || status == GoBildaPinpointDriver.DeviceStatus.CALIBRATING
                || status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) {
            // * 從第一次讀壞開始計時：動作花了很久、剛好接著讀壞一圈，不算斷線
            // ! 里程輪已經斷線時不能重新計時，否則警告會消失 0.2 s
            if (lastPoseOk) lastGoodPoseNanos = SwerveModule.nanoClock.getAsLong();
            lastPoseOk = false;
            unreadable = true;
            sawCalibrating |= status == GoBildaPinpointDriver.DeviceStatus.CALIBRATING;
            // * 偶爾讀壞一圈沿用上一圈的速度；當成 0 的話，自動會以為被擋住而急煞
            if (isPoseLost()) velXMps = velYMps = velOmegaRadPerSec = 0.0;
            return;
        }
        // * 斷線夠久才接回來：可能重開機過，設定要重寫；位置從 0 開始的話，換回斷線前的位置與朝向
        if (unreadable && isPoseLost() && restoreAfterReboot()) return;
        unreadable = false;
        sawCalibrating = false;
        // ! 里程輪線掉了位置就不會動，自動會一直往前衝：只有 READY 才算「知道車子在哪裡」
        lastPoseOk = status == GoBildaPinpointDriver.DeviceStatus.READY;
        if (lastPoseOk) lastGoodPoseNanos = SwerveModule.nanoClock.getAsLong();
        if (!isHubHeadingOk()) heading = SwerveMath.angleWrapRad(pinpoint.getHeading(AngleUnit.RADIANS));
        poseX = pinpoint.getPosX(DistanceUnit.METER);
        poseY = pinpoint.getPosY(DistanceUnit.METER);
        velXMps = pinpoint.getVelX(DistanceUnit.METER);
        velYMps = pinpoint.getVelY(DistanceUnit.METER);
        velOmegaRadPerSec = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
    }

    /** 輪型、pod offset、方向（跟 Pedro 共用 GyroConstants）；Pinpoint 斷電後會忘記，要重寫 */
    private void configurePinpoint() {
        pinpoint.setEncoderResolution(GyroConstants.kPinpointPodType);
        pinpoint.setOffsets(xPodOffsetMm, yPodOffsetMm, DistanceUnit.MM);
        pinpoint.setEncoderDirections(GyroConstants.kPinpointXPodDirection,
                GyroConstants.kPinpointYPodDirection);
    }

    /**
     * Pinpoint 斷線後第一次又讀得到時呼叫
     * * 重開機的 Pinpoint 會把當下方向當成 0°，不換回來的話，場地視角會整個轉錯
     * ! 斷線那段時間車子轉了多少沒有人知道，所以仍然算「斷線過」，要駕駛按 A 確認
     *
     * @return true = 已換回斷線前的位置與朝向，這一圈讀到的不要用
     */
    private boolean restoreAfterReboot() {
        configurePinpoint();
        boolean readsZero = Math.hypot(pinpoint.getPosX(DistanceUnit.METER), pinpoint.getPosY(DistanceUnit.METER)) < kRebootedMeters
                && Math.abs(SwerveMath.angleWrapRad(pinpoint.getHeading(AngleUnit.RADIANS))) < kRebootedRad;
        boolean wasZero = Math.hypot(poseX, poseY) < kRebootedMeters && Math.abs(heading) < kRebootedRad;
        // * 看過「校正中」就一定是重開機；沒看到的話，用「讀到的位置從 0 開始」判斷
        if (!sawCalibrating && (!readsZero || wasZero)) return false;
        resetOdometry(getPose());
        unreadable = false;
        sawCalibrating = false;
        poseBroken = true;
        headingBroken = !isHubHeadingOk();   // Hub IMU 一直都在算，朝向沒有歪
        return true;
    }

    /** 實測速度，場地座標 +x (m/s)；Pinpoint 斷線時是 0 */
    public double getVelXMps() {
        return velXMps;
    }

    /** 實測速度，場地座標 +y (m/s)；Pinpoint 斷線時是 0 */
    public double getVelYMps() {
        return velYMps;
    }

    /** 實測角速度 (rad/s，逆時針為正)；Pinpoint 斷線時是 0 */
    public double getVelOmegaRadPerSec() {
        return velOmegaRadPerSec;
    }

    /** 實測車速 (m/s，不分方向) */
    public double getSpeedMps() {
        return Math.hypot(velXMps, velYMps);
    }

    /** true = 讀不到 Pinpoint 或里程輪超過 kPoseLostSec，位置已經不能相信（自動要停車） */
    public boolean isPoseLost() {
        return (SwerveModule.nanoClock.getAsLong() - lastGoodPoseNanos) / 1e9 > GyroConstants.kPoseLostSec;
    }

    /**
     * true = 上次設定位置（resetOdometry、A 鍵）之後斷線過
     * ! 接回來時會換回斷線前的位置與朝向，但斷線期間的移動沒有算到，所以仍然不能完全相信
     */
    public boolean isPoseBroken() {
        return poseBroken;
    }

    /** true = 現在讀得到朝向（偶爾讀壞一圈不算；只掉里程輪線、或 Hub IMU 正常時也是 true） */
    public boolean isHeadingReadable() {
        return isHubHeadingOk() || !(unreadable && isPoseLost());
    }

    /** true = 朝向正在用 Control Hub 的 IMU；false = 沒有選用，或讀不到已改回 Pinpoint */
    public boolean isHubHeadingOk() {
        return hubHeading != null && hubHeading.isOk();
    }

    /** true = 斷線期間連朝向都讀不到，車頭方向可能歪了，要駕駛按 A（只掉里程輪線時是 false） */
    public boolean isHeadingBroken() {
        return headingBroken;
    }

    /**
     * 重新校正 Pinpoint 的 IMU（自動 Init 用；TeleOp 沿用 Auto 位置時不要呼叫）
     * ! 車子要完全靜止；約需 0.5 s，期間會卡住呼叫的執行緒，只能在 INIT 用
     * ! 校正後要接著呼叫 resetOdometry()
     *
     * @return true = Pinpoint 回報 READY
     */
    public boolean recalibrateImu() {
        pinpoint.recalibrateIMU();
        // * 先固定等一段時間：剛送出命令時讀到的可能還是舊的 READY
        long startNanos = System.nanoTime();
        while ((System.nanoTime() - startNanos) / 1e9 < GyroConstants.kImuCalibrateTimeoutSec) {
            try {
                Thread.sleep(20);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return false;
            }
            if ((System.nanoTime() - startNanos) / 1e9 < GyroConstants.kImuCalibrateMinSec) continue;
            pinpoint.update();
            if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) return true;
        }
        return false;
    }

    /** 機器人朝向 (rad, -π ~ π，逆時針為正)：periodic() 讀到的值 */
    public double getHeading() {
        return heading;
    }

    /** 目前位置（單位 m / rad） */
    public Pose2d getPose() {
        return new Pose2d(poseX, poseY, heading);
    }

    /**
     * 重設位置與朝向（單位 m / rad）
     * ! Pinpoint 要一起設，不然下一圈 periodic() 會被舊位置蓋掉
     */
    public void resetOdometry(Pose2d pose) {
        pinpoint.setPosX(pose.getX(), DistanceUnit.METER);
        pinpoint.setPosY(pose.getY(), DistanceUnit.METER);
        setHeading(pose.getHeading());
        poseX = pose.getX();
        poseY = pose.getY();
    }

    /** 把目前朝向設成駕駛視角 kDriverForwardHeadingRad，代表「車頭現在朝駕駛手的前方」（調參網頁、模擬器用；TeleOp 的 A 鍵不改朝向） */
    public void resetDriverForward() {
        setHeading(TeleOpStartConstants.kDriverForwardHeadingRad);
    }

    /** true = 起始位置來自 Auto；false = TeleOpStartConstants */
    public boolean wasStartPoseFromAuto() {
        return startPoseFromAuto;
    }

    /** Pinpoint 狀態文字（telemetry 用），例如 "READY" */
    public String getPinpointStatus() {
        return pinpoint.getDeviceStatus().name();
    }

    // =====================================================================
    // 4. 控制輸出
    // =====================================================================

    /**
     * 以底盤速度開車
     *
     * @param vxMps          往前速度 (m/s)；fieldRelative 時是場地 +x
     * @param vyMps          往左速度 (m/s)；fieldRelative 時是場地 +y
     * @param omegaRadPerSec 逆時針角速度 (rad/s)
     * @param fieldRelative  true = 以場地為準（field-centric）
     * @param dtSec          這一圈的時間 (s)，用來估計這圈中間的朝向；0 = 不補償
     */
    public void drive(double vxMps, double vyMps, double omegaRadPerSec, boolean fieldRelative, double dtSec) {
        drive(vxMps, vyMps, omegaRadPerSec, fieldRelative, dtSec, false);
    }

    /** 同上；steerOnly = true 時只把輪子轉到這個速度要的方向，驅動馬達不出力（自寫自動起步先對輪用） */
    public void drive(double vxMps, double vyMps, double omegaRadPerSec, boolean fieldRelative, double dtSec,
                      boolean steerOnly) {
        // 4-1 場地速度 → 車身速度
        // * 用「這圈中間的朝向」heading + ω × dt / 2，邊轉邊走時路線才不會偏
        // ! ω 用 Pinpoint 實測的，不是搖桿要求的：4-3 縮小輪速後車子轉得比要求慢，用要求值會補過頭
        // * 轉向伺服的延遲不用在這裡補：TurnController 有目標轉速前饋，輪子不會落後
        double forwardMps = vxMps, leftMps = vyMps;
        if (fieldRelative) {
            double midHeadingRad = heading + velOmegaRadPerSec * dtSec / 2.0;
            double cos = Math.cos(midHeadingRad), sin = Math.sin(midHeadingRad);
            forwardMps = vxMps * cos + vyMps * sin;
            leftMps = -vxMps * sin + vyMps * cos;
        }

        // 4-2 車身速度 → 每顆輪子的方向與速度：車身平移 + 自轉在輪子位置造成的速度
        double fastestMps = 0.0;
        for (int i = 0; i < 4; i++) {
            double wheelForwardMps = forwardMps - omegaRadPerSec * DriveConstants.kWheelYMeters[i];
            double wheelLeftMps = leftMps + omegaRadPerSec * DriveConstants.kWheelXMeters[i];
            targetMps[i] = Math.hypot(wheelForwardMps, wheelLeftMps);
            targetRad[i] = targetMps[i] > 1e-6 ? Math.atan2(wheelLeftMps, wheelForwardMps) : 0.0;
            fastestMps = Math.max(fastestMps, targetMps[i]);
        }

        // 4-3 有輪子超過「目前電壓下跑得到的速度」→ 四顆等比例縮小
        // ! 先縮再補償：之後每輪功率一定 ≤ 1，不會單輪被 clamp 讓合力方向歪掉
        double compVolts = voltageCompensation ? batteryVolts : DriveConstants.kNominalVoltageVolts;
        double achievableMps = computeAchievableSpeedMps(compVolts);
        if (fastestMps > achievableMps) {
            for (int i = 0; i < 4; i++) targetMps[i] = targetMps[i] / fastestMps * achievableMps;
        }
        double voltageScale = DriveConstants.kNominalVoltageVolts / compVolts;

        // 4-4 對準降速：四顆取平均，用同一個倍率（推力比例不變，合力方向才不會歪）
        // * 功率乘的是開根號後的值：輪子一開始轉就早一點出力（差 60° 時 0.50 → 0.71）
        // ! lastDriveScale 留著沒開根號的：自寫自動用它判斷輪子有沒有對準
        lastDriveScale = alignmentScale();
        double alignedPowerScale = steerOnly ? 0.0 : Math.sqrt(lastDriveScale);

        // 4-5 各輪實際速度（給收油煞車用）與「還要轉幾度」
        // * 沒開電壓補償時，滿電的車本來就跑得比目標快一點，要先除掉，否則定速時會一直誤判成要煞車
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double groundForwardMps = velXMps * cos + velYMps * sin;   // 場地 → 車身座標
        double groundLeftMps = -velXMps * sin + velYMps * cos;
        double overSpeed = Math.max(1.0, batteryVolts / compVolts);
        double meanErrorRad = 0.0, meanGroundMps = 0.0;
        for (int i = 0; i < 4; i++) {
            sideErrorRad[i] = modules[i].getSideErrorRad(targetRad[i]);
            groundMps[i] = wheelGroundMps(i, groundForwardMps, groundLeftMps) / overSpeed;
            meanErrorRad += sideErrorRad[i] / 4.0;
            meanGroundMps += Math.abs(groundMps[i]) / 4.0;
        }

        // 4-6 四顆要轉的角度幾乎一樣（平移）→ 用平均一起決定要不要翻面
        // ! 各自決定的話，剛好在門檻邊會因為雜訊有的翻、有的不翻，車頭會被甩 10° ~ 20°
        // * 四顆角度不同（正在自轉）→ 各自決定，而且不看輪速：
        // * 這時多轉幾十度會讓車頭多甩一段，早點翻面比較好
        boolean together = true;
        for (double errorRad : sideErrorRad) together &= Math.abs(errorRad - meanErrorRad) < kSameTurnRad;

        // 4-7 輸出
        for (int i = 0; i < 4; i++) {
            boolean flip = together ? SwerveModule.shouldFlip(meanErrorRad, meanGroundMps)
                    : SwerveModule.shouldFlip(sideErrorRad[i], 0.0);
            modules[i].setDesiredState(targetMps[i], targetRad[i], voltageScale, alignedPowerScale, groundMps[i], flip);
        }
    }

    /** 第 i 顆輪子沿目前輪向的實際速度 (m/s)：車身速度 + 旋轉 × 輪子位置，投影到輪向 */
    private double wheelGroundMps(int i, double forwardMps, double leftMps) {
        double angleRad = modules[i].getAngleRad();
        return (forwardMps - velOmegaRadPerSec * DriveConstants.kWheelYMeters[i]) * Math.cos(angleRad)
                + (leftMps + velOmegaRadPerSec * DriveConstants.kWheelXMeters[i]) * Math.sin(angleRad);
    }

    /**
     * 只轉輪子、不驅動：先把四顆輪子轉到指定的行進方向（自動等待時預先對準下一段）
     *
     * @param fieldDirectionRad 行進方向 (rad，場地座標)
     * @return true = 四顆都已對準（之後可以改呼叫 stopModules）
     */
    public boolean aimWheels(double fieldDirectionRad) {
        double targetRad = fieldDirectionRad - heading;
        boolean aligned = true;
        for (SwerveModule module : modules) {
            module.setDesiredPower(targetRad, 0.0, false);
            aligned &= Math.abs(module.getAngleErrorRad()) < ModuleConstants.kTurningLeaveRad;
        }
        return aligned;
    }

    /** 卡住（推很久都不轉）的 pod 代號，例如 "FL BR"；都正常就是空字串 */
    public String getStalledPods() {
        StringBuilder names = new StringBuilder();
        for (SwerveModule module : modules) {
            if (module.isTurnStalled()) names.append(names.length() == 0 ? "" : " ").append(module.getName());
        }
        return names.toString();
    }

    /** 還沒存零點的 pod 代號，例如 "FL BR"；都存過就是空字串（INIT 畫面用） */
    public String getUnsavedPods() {
        StringBuilder names = new StringBuilder();
        for (SwerveModule module : modules) {
            if (!module.isOffsetSaved()) names.append(names.length() == 0 ? "" : " ").append(module.getName());
        }
        return names.toString();
    }

    /** 上一次的輪子對準程度，範圍 0 ~ 1（telemetry、自寫自動起步用） */
    public double getLastDriveScale() {
        return lastDriveScale;
    }

    /** 開 / 關驅動電壓補償（預設 kAutoVoltageCompensation；TeleOp 傳 kTeleOpVoltageCompensation） */
    public void setVoltageCompensation(boolean enabled) {
        voltageCompensation = enabled;
    }

    /** 即時更換驅動前饋：功率 = kS × sign(v) + kV × v（調參用；平常用 Constants 的值） */
    public void setDriveFeedforward(double ksPower, double kvPowerPerMps) {
        driveKsPower = ksPower;
        driveKvPowerPerMps = kvPowerPerMps;
        for (SwerveModule module : modules) module.setDriveFeedforward(ksPower, kvPowerPerMps);
    }

    /** 即時更換兩顆里程計輪的安裝位置 (mm)（調參用；正負號見 GyroConstants 3-2-1） */
    public void setPodOffsetsMm(double xPodOffsetMm, double yPodOffsetMm) {
        this.xPodOffsetMm = xPodOffsetMm;   // 斷線接回來要重寫的也是這組
        this.yPodOffsetMm = yPodOffsetMm;
        pinpoint.setOffsets(xPodOffsetMm, yPodOffsetMm, DistanceUnit.MM);
    }

    /** 最近一次讀到的電池電壓 (V) */
    public double getBatteryVolts() {
        return batteryVolts;
    }

    /** 停止所有模組 */
    public void stopModules() {
        for (SwerveModule module : modules) {
            module.stop();
        }
    }

    /** 取得單顆模組（0 FL、1 FR、2 BL、3 BR）；調參、Panels、模擬器用 */
    public SwerveModule getModule(int index) {
        return modules[index];
    }

    // =====================================================================
    // 5. Telemetry
    // =====================================================================

    /**
     * 每個 OpMode 都要看的幾行（只在 10 Hz 的週期呼叫）
     * 有問題時才會多出「!」開頭的行，並寫出要怎麼處理
     */
    public void addTelemetry(Telemetry telemetry) {
        // 5-1 要處理的問題
        if (isPoseLost()) {
            telemetry.addLine("! 讀不到 Pinpoint：檢查 I2C 線與里程輪線"
                    + (isHeadingReadable() ? "" : "；手動可按 Y 改成車頭視角"));
        }
        if (hubHeading != null && !hubHeading.isOk()) telemetry.addLine(HubHeading.kLostMessage);
        String stalledPods = getStalledPods();
        if (!stalledPods.isEmpty()) telemetry.addLine("! 轉向卡住：" + stalledPods + "（檢查齒輪、伺服線）");
        if (batteryVolts < DriveConstants.kLowBatteryVolts) telemetry.addLine("! 電池偏低，請更換");

        // 5-2 平常的數值
        telemetry.addData("電池", "%.1f V", batteryVolts);
        telemetry.addData("位置", "x %.2f m   y %.2f m   朝向 %.0f°", poseX, poseY, Math.toDegrees(heading));
        telemetry.addData("車速", "%.2f m/s（極速的 %.0f%%）", getSpeedMps(),
                100.0 * getSpeedMps() / DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
    }

    // =====================================================================
    // 6. 內部計算
    // =====================================================================

    /** Bulk read 設成自動快取（Pedro Constants 與測試 OpMode 也呼叫這裡） */
    public static void enableBulkRead(HardwareMap hardwareMap) {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }

    /**
     * 讀電池電壓；讀到 ≤ 0 或 NaN 就保留上一次的值
     * ! 不擋的話補償倍率 = 12 / 0 → 無限大，馬達會直接全速
     */
    private void readBatteryVolts() {
        lastVoltageNanos = SwerveModule.nanoClock.getAsLong();
        double volts = voltageSensor.getVoltage();
        if (volts > 0.0) batteryVolts = volts;
    }

    /**
     * 四顆輪子的對準程度，範圍 0 ~ 1（驅動功率再乘上它的平方根，見 4-4）
     *   每顆：|cos 輪向誤差|，會出力的輪子取平均（轉向卡住的不算，否則一顆壞掉會拖慢全車）
     *     差    0°     15°    30°    45°    60°    90°
     *     對準  1.00   0.97   0.87   0.71   0.50   0
     *     功率  1.00   0.98   0.93   0.84   0.71   0
     *   * 差 90° 以內：差越多推越小力，車子才不會先往旁邊跑太多；輪子轉過來，力道就跟著回來
     *   ! 90° 到翻面門檻之間仍會短暫往反方向推（見 SwerveModule.shouldFlip）
     *   ! Pedro 的公式是四顆全部平均，不會排除卡住的
     *   * 平順變化，不可以「先壓住再一口氣放開」（會暴衝）
     *   * 停著往側面全推（模擬）：先往前偏 12 → 6 cm，代價是慢約 0.08 s 到 1 m/s（不開根號：4.5 cm、慢 0.11 s）
     */
    private double alignmentScale() {
        double sum = 0.0, stalledSum = 0.0;
        int count = 0, stalledCount = 0;
        for (int i = 0; i < 4; i++) {
            if (Math.abs(targetMps[i]) < ModuleConstants.kMinDriveSpeedMps) continue;   // 這顆不會出力
            double aligned = Math.abs(Math.cos(targetRad[i] - modules[i].getAngleRad()));
            if (modules[i].isTurnStalled()) {
                stalledSum += aligned;
                stalledCount++;
            } else {
                sum += aligned;
                count++;
            }
        }
        if (count > 0) return sum / count;
        // ! 要出力的全部卡住（伺服沒電）時也要照樣降速，不然會用全力往錯的方向衝
        return stalledCount > 0 ? stalledSum / stalledCount : 1.0;
    }

    /** 把目前朝向設成指定值 (rad)：Pinpoint 與 Hub IMU 一起設，其中一個斷線時才接得上 */
    private void setHeading(double headingRad) {
        // * 這一圈的速度是用舊朝向算的，要跟著轉到新座標：JoystickDrive 馬上就會拿去用
        double turnRad = headingRad - heading;
        double oldVelXMps = velXMps;
        velXMps = oldVelXMps * Math.cos(turnRad) - velYMps * Math.sin(turnRad);
        velYMps = oldVelXMps * Math.sin(turnRad) + velYMps * Math.cos(turnRad);
        pinpoint.setHeading(headingRad, AngleUnit.RADIANS);
        if (hubHeading != null) hubHeading.setHeadingRad(headingRad);
        heading = SwerveMath.angleWrapRad(headingRad);
        poseBroken = isPoseLost();   // 重新設定過就可以再相信；還在斷線就不行
        headingBroken = !isHeadingReadable();
    }

    /**
     * 指定電壓下的可達速度 (m/s)：功率 1.0 時 kS + kV × v = 電壓 / 標稱電壓，解出 v
     * ! 電壓極低時可能 ≤ 0，至少當成 kMinAchievableSpeedMps，避免 normalize 除以 0 或負值
     */
    private double computeAchievableSpeedMps(double compVolts) {
        double achievableMps = (compVolts / DriveConstants.kNominalVoltageVolts - driveKsPower)
                / driveKvPowerPerMps;
        return Math.max(achievableMps, DriveConstants.kMinAchievableSpeedMps);
    }

    // =====================================================================
    // 7. Auto → TeleOp 位置交接
    // =====================================================================
    // * static 欄位換 OpMode 也不會清掉，所以 Auto 存的位置 TeleOp 讀得到
    // ! 重開 Robot Controller App 或斷電後就沒有了，TeleOp 會改用 TeleOpStartConstants

    /**
     * 每圈呼叫：存目前位置，下一個 OpMode 接著用
     * * 斷線過就不再存，留著斷線前那一筆（最後一次確定正確的位置）
     */
    public void savePoseForTeleOp() {
        if (!poseBroken) savePose(getPose());
    }

    /** 直接存一個位置（單位 m / rad；Pedro 是 in，要先換算） */
    public static synchronized void savePose(Pose2d pose) {
        savedPose = pose;
        savedAtNanos = System.nanoTime();
    }

    /** 上一個 OpMode 存的位置；沒有存值或超過 kAutoPoseValidSec 回傳 null */
    private static synchronized Pose2d getSavedPose() {
        double ageSec = (System.nanoTime() - savedAtNanos) / 1e9;
        return ageSec <= TeleOpStartConstants.kAutoPoseValidSec ? savedPose : null;
    }

    // =====================================================================
    // 8. 內部類別
    // =====================================================================

    /**
     * HubHeading：Control Hub 內建 IMU 的朝向（這裡與 PedroConstants 的 SafePinpoint 共用）
     *
     * 朝向 = IMU 的 yaw + offsetRad；重設朝向只改 offsetRad，不動 IMU
     * ! 讀取失敗時 SDK 會回傳 yaw = 0，不能直接採用，要看 acquisitionTime 是不是 0
     * * 做法：偶爾讀壞沿用上一圈；連續讀不到 kPoseLostSec → isOk() = false，改用 Pinpoint，要重新按 INIT 才會再用
     */
    public static final class HubHeading {
        public static final String kLostMessage = "! 讀不到 Control Hub IMU，朝向已改用 Pinpoint：重新按 INIT，還是不行就重開機";

        private final IMU imu;
        private double yawRad;           // 單位 rad：最近一次讀到的 yaw
        private double offsetRad;        // 單位 rad
        private boolean lastReadOk = true;
        private long firstBadNanos;      // 單位 ns：從什麼時候開始連續讀不到
        private boolean lost;            // true = 斷線過，這個 OpMode 不再使用

        /** 沒有選用（kUseControlHubImu = false）就回傳 null，完全不碰 IMU，loop 不會變慢 */
        public static HubHeading createIfEnabled(HardwareMap hardwareMap) {
            return GyroConstants.kUseControlHubImu ? new HubHeading(hardwareMap) : null;
        }

        /** 建立時的車頭方向 = 0 */
        private HubHeading(HardwareMap hardwareMap) {
            imu = hardwareMap.get(IMU.class, GyroConstants.kControlHubImuName);
            lost = !imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    GyroConstants.kControlHubLogoFacing, GyroConstants.kControlHubUsbFacing)));
            // * 剛設定完可能還讀不到，最多等 kPoseLostSec（只在 INIT 發生）
            long startNanos = System.nanoTime();
            while (!lost && !read()) lost = (System.nanoTime() - startNanos) / 1e9 > GyroConstants.kPoseLostSec;
            offsetRad = -yawRad;
        }

        /** 每圈呼叫一次。回傳 false = 已經斷線，改用 Pinpoint 的朝向 */
        public boolean update() {
            if (lost) return false;
            if (read()) {
                lastReadOk = true;
                return true;
            }
            long nowNanos = SwerveModule.nanoClock.getAsLong();
            if (lastReadOk) firstBadNanos = nowNanos;
            lastReadOk = false;
            lost = (nowNanos - firstBadNanos) / 1e9 > GyroConstants.kPoseLostSec;
            return !lost;
        }

        /** 讀一次 IMU；讀失敗回傳 false，yawRad 不變 */
        private boolean read() {
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            if (angles.getAcquisitionTime() == 0) return false;
            yawRad = angles.getYaw(AngleUnit.RADIANS);
            return true;
        }

        public boolean isOk() {
            return !lost;
        }

        /** 朝向 (rad, -π ~ π，逆時針為正) */
        public double getHeadingRad() {
            return SwerveMath.angleWrapRad(yawRad + offsetRad);
        }

        /** 把現在的車頭方向設成指定值 (rad)；先重讀一次，上一圈的 yaw 可能已經舊了 */
        public void setHeadingRad(double headingRad) {
            if (!lost) read();
            offsetRad = headingRad - yawRad;
        }
    }
}
