package org.firstinspires.ftc.teamcode.Swerve;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.command.SubsystemBase;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveModuleState;

// [前版] SwerveDriveOdometry 需要 SwerveModule.getState()（已註解），里程計改用自己寫的版本
// import com.qualcomm.robotcore.util.ElapsedTime;
// import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveDriveOdometry;

/**
 * FTC 版 Swerve 底盤
 *
 *   四顆 SwerveModule + SolversLib SwerveDriveKinematics（運動學）
 *   + 陀螺儀（Pinpoint 或 IMU）+ 里程計（只用 Pinpoint 里程計輪；驅動馬達沒有 encoder）
 *   繼承 SolversLib 的 SubsystemBase：
 *     - 用 CommandOpMode 時，CommandScheduler 會自動呼叫 periodic()
 *     - 用一般 LinearOpMode 時，OpMode 每個 loop 要自己呼叫 periodic()
 *
 *   里程計（位置來源）：
 *     - Pinpoint 正常（READY）→ 用 Pinpoint 兩顆里程計輪的位置（輪子打滑也不受影響）
 *     - 用 IMU、或 Pinpoint 里程計輪故障 → 位置停在最後一筆（LOST），不再更新
 *       ! 驅動馬達沒有 encoder，沒有備援位置來源；Auto 要用 isPinpointReady() 判斷能不能信任位置
 *   不使用 SwerveDriveOdometry，前一版的程式以註解保留，標示 [前版]。
 *
 * 起始位置（建構子 4-5，不呼叫 resetPosAndIMU 歸零）：
 *   - PoseStorage 有 Auto 存的位置且沒過期 → 從 Auto 結束的位置開始
 *   - 否則 → TeleOpStartConstants
 *
 * 輸出流程（7-4，計畫 0-d）：
 *   補償電壓 = voltageCompensation ? 電池電壓 : 標稱電壓
 *   voltageCompensation 預設 kAutoVoltageCompensation；TeleOp 用 setVoltageCompensation() 改成 kTeleOpVoltageCompensation
 *   可達速度 = (補償電壓 / 標稱電壓 − kS) / kV（至少 kMinAchievableSpeedMps）
 *   normalizeWheelSpeeds(可達速度) → 四輪平均 |cos(輪向誤差)| → 各模組 setDesiredState(state, 補償電壓, 平均 cos)
 *   模組內：功率 = 前饋(v) × 標稱電壓 / 補償電壓 × 平均 cos（只補償驅動馬達，見 SwerveModule 9-2）
 *   * 平均 cos 跟 Pedro Swerve.applyDrive() 同一種做法：四輪同一個倍率，功率比例不變
 *
 * 駕駛視角（TeleOpStartConstants.kDriverForwardHeadingDeg）：
 *   resetDriverForward() 把朝向設成這個角度，代表「車頭現在朝駕駛手的前方」
 *
 * 陀螺儀選擇（GyroConstants.kUsePinpoint）：
 *   true  → 只找 Pinpoint；找不到才去找 IMU
 *   false → 只找 IMU，不會去找 Pinpoint
 *
 * 檔案分區：
 *   1. 欄位：模組
 *   2. 欄位：陀螺儀
 *   3. 欄位：里程計、電壓補償、Pinpoint 狀態、起始位置 / 駕駛視角
 *   4. 建構子
 *   5. 陀螺儀 / 朝向（含駕駛視角）
 *   6. 里程計（含 Pinpoint 狀態）
 *   7. 控制輸出（含電壓 / 可達速度）
 *   8. Telemetry 顯示
 *   9. 內部計算（陀螺儀、電池電壓、四輪平均 cos）
 *  10. GyroType（陀螺儀種類）、OdometrySource（位置來源）
 */
public class SwerveSubsystem extends SubsystemBase {

    // =====================================================================
    // 1. 欄位：模組（順序：FL, FR, BL, BR）
    // =====================================================================

    private final SwerveModule frontLeft;
    private final SwerveModule frontRight;
    private final SwerveModule backLeft;
    private final SwerveModule backRight;
    private final SwerveModule[] modules;

    // =====================================================================
    // 2. 欄位：陀螺儀（只會有其中一個不是 null）
    // =====================================================================

    private GoBildaPinpointDriver pinpoint = null;
    private IMU imu = null;
    private GyroType gyroType = GyroType.NONE;
    // * IMU 沒有 setHeading：resetYaw() 後讀到 0，再加這個值，才能把朝向設成任意角度
    private double imuHeadingOffsetRad = 0.0;   // 單位 rad

    // =====================================================================
    // 3. 欄位：里程計
    // =====================================================================

    private double heading = 0.0;      // 最新朝向 (rad, -π ~ π)
    private double poseX = 0.0;        // 場地座標 x (m)
    private double poseY = 0.0;        // 場地座標 y (m)
    private OdometrySource odometrySource = OdometrySource.LOST; // 這個 loop 的位置來源

    // 3-1 電壓補償（periodic() 每個 loop 讀一次電壓，setModuleStates() 使用）
    private final VoltageSensor voltageSensor;
    private double batteryVolts = DriveConstants.kNominalVoltageVolts;  // 單位 V：最近一次讀到的有效電池電壓
    // * 預設用 Auto 的設定：Auto / 調參 OpMode 不用額外呼叫，只有 TeleOp 要改
    private boolean voltageCompensation = DriveConstants.kAutoVoltageCompensation;

    // 3-1-1 最近一次 setModuleStates() 用的四輪平均 |cos|（telemetry / 除錯用）
    private double lastDriveScale = 1.0;

    // 3-2 Pinpoint 狀態（periodic() 6-6 讀到的那一筆；不是 Pinpoint 時為 null）
    private GoBildaPinpointDriver.DeviceStatus pinpointStatus = null;

    // 3-3 起始位置來源 / 駕駛視角
    private boolean startPoseFromAuto = false;  // true = 建構子用了 PoseStorage（Auto 結束的位置）
    // * deg → rad 只在這裡換算一次（SwerveJoystickCmd 透過 getDriverForwardHeadingRad() 取用）
    private static final double kDriverForwardHeadingRad =
            Math.toRadians(TeleOpStartConstants.kDriverForwardHeadingDeg);

    // [前版] SolversLib SwerveDriveOdometry（用輪速積分，需要 SwerveModule.getState()）
    // private final SwerveDriveOdometry odometer;
    // private final ElapsedTime odometryTimer = new ElapsedTime();

    // =====================================================================
    // 4. SwerveSubsystem 建構子
    // =====================================================================

    public SwerveSubsystem(HardwareMap hardwareMap) {
        // 4-1 Bulk read 自動快取，減少每個 loop 的讀取時間
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // 4-2 建立四顆模組
        frontLeft = new SwerveModule(hardwareMap, DriveConstants.kFrontLeftPod);

        frontRight = new SwerveModule(hardwareMap, DriveConstants.kFrontRightPod);

        backLeft = new SwerveModule(hardwareMap, DriveConstants.kBackLeftPod);

        backRight = new SwerveModule(hardwareMap, DriveConstants.kBackRightPod);

        modules = new SwerveModule[]{frontLeft, frontRight, backLeft, backRight};

        // 4-3 陀螺儀（取代 FRC 的 navX + 延遲 1 秒歸零的 Thread）
        initGyro(hardwareMap);

        // 4-4 電壓感測器（跟 Pedro 一樣取第一個）
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        updateBatteryVolts();  // * 先讀一次，第一圈 periodic() 之前 getBatteryVolts() 就有值

        // 4-5 起始位置：Auto 存的位置沒過期就用它，否則用 TeleOp 起始位置
        // ! consume() 取出後就清掉：任何 OpMode 建立 SwerveSubsystem 都會用掉這筆存值
        Pose2d autoEndPose = TeleOpStartConstants.kUseAutoEndPose
                ? PoseStorage.consume(TeleOpStartConstants.kAutoPoseValidSec) : null;
        if (autoEndPose != null) {
            // 4-5-1 Auto 結束的位置（已經是 m / rad）
            resetOdometry(autoEndPose);
            startPoseFromAuto = true;
        } else {
            // 4-5-2 TeleOp 起始位置（in / deg → m / rad 只在這裡換算一次）
            resetOdometry(
                    DistanceUnit.INCH.toMeters(TeleOpStartConstants.kStartXInches),
                    DistanceUnit.INCH.toMeters(TeleOpStartConstants.kStartYInches),
                    Math.toRadians(TeleOpStartConstants.kStartHeadingDeg));
            startPoseFromAuto = false;
        }
    }

    // =====================================================================
    // 5. 陀螺儀 / 朝向
    // =====================================================================

    /** 目前使用的陀螺儀種類 */
    public GyroType getGyroType() {
        return gyroType;
    }

    /** 機器人朝向 (rad, -π ~ π，逆時針為正)，為 periodic() 讀到的值 */
    public double getHeading() {
        return heading;
    }

    /** 機器人朝向 (度)，給 telemetry 看 */
    public double getHeadingDegrees() {
        return Math.toDegrees(heading);
    }

    /** 機器人朝向（SolversLib Rotation2d，與 FRC 的 getRotation2d() 相同用法） */
    public Rotation2d getRotation2d() {
        return new Rotation2d(heading);
    }

    /** 把目前朝向設為 0（車頭現在朝場地 +x） */
    public void zeroHeading() {
        setGyroHeading(0.0);
    }

    /**
     * 把目前朝向設成駕駛視角 kDriverForwardHeadingDeg（TeleOp A 鍵）
     * 代表「車頭現在朝駕駛手的前方」；kDriverForwardHeadingDeg = 0 時跟 zeroHeading() 相同
     */
    public void resetDriverForward() {
        setGyroHeading(kDriverForwardHeadingRad);
    }

    /** 駕駛視角：駕駛手「搖桿往前」對應的場地朝向 (rad)，SwerveJoystickCmd field-centric 轉換用 */
    public double getDriverForwardHeadingRad() {
        return kDriverForwardHeadingRad;
    }

    // =====================================================================
    // 6. 里程計
    // =====================================================================

    /** 目前位置（SolversLib Pose2d，單位 m / rad） */
    public Pose2d getPose() {
        return new Pose2d(poseX, poseY, new Rotation2d(heading));

        // [前版]
        // return odometer.getPoseMeters();
    }

    /** 目前位置（FTC SDK 的 Pose2D，需要跟 FTC 其他 API 配合時用） */
    public Pose2D getFtcPose() {
        return new Pose2D(DistanceUnit.METER, poseX, poseY, AngleUnit.RADIANS, heading);
    }

    /** 重設位置與朝向 (m, m, rad) */
    public void resetOdometry(double xMeters, double yMeters, double headingRad) {
        // 6-1 朝向寫回陀螺儀
        setGyroHeading(headingRad);

        // 6-2 位置歸位
        poseX = xMeters;
        poseY = yMeters;
        if (gyroType == GyroType.PINPOINT) {
            // * Pinpoint 的位置也要一起設，不然下一個 loop 會被 Pinpoint 的舊位置蓋掉
            pinpoint.setPosX(xMeters, DistanceUnit.METER);
            pinpoint.setPosY(yMeters, DistanceUnit.METER);
        }

        // [前版]
        // odometer.resetPosition(pose, new Rotation2d(readGyroHeading()));
    }

    /** 重設位置（SolversLib Pose2d 版本） */
    public void resetOdometry(Pose2d pose) {
        resetOdometry(pose.getX(), pose.getY(), pose.getRotation().getRadians());
    }

    /** 重設位置（FTC SDK Pose2D 版本） */
    public void resetOdometry(Pose2D pose) {
        resetOdometry(pose.getX(DistanceUnit.METER), pose.getY(DistanceUnit.METER),
                pose.getHeading(AngleUnit.RADIANS));
    }

    /**
     * SubsystemBase 的 periodic()：
     *   CommandOpMode 會由 CommandScheduler 自動呼叫；
     *   一般 OpMode 要在每個 loop 自己呼叫一次（在 drive 之前）。
     */
    @Override
    public void periodic() {
        // 6-3 每顆模組讀一次轉向編碼器（含合理檢查），後面的控制都用這次的快取
        for (SwerveModule module : modules) {
            module.update();
        }

        // 6-4 讀一次電池電壓（不論有沒有開補償都讀：telemetry / getBatteryVolts() 要用）
        // * 每個 loop 只讀一次（電壓讀取沒有 bulk 快取，每讀一次就是一個 Hub 命令）
        updateBatteryVolts();

        // 6-5 讀陀螺儀（Pinpoint 會連位置一起讀）
        double newHeadingRad = readGyroHeading();
        // ! 陀螺儀斷線 / 讀取失敗可能回傳 NaN，算出來的輪子功率也會是 NaN，這筆丟掉沿用上一筆
        if (isFinite(newHeadingRad)) {
            heading = newHeadingRad;
        }

        // 6-6 Pinpoint 里程計輪正常 → 位置用 Pinpoint；否則位置停在最後一筆（LOST）
        // ! 驅動馬達沒有 encoder，Pinpoint 故障期間位置完全不會更新
        // ! Pinpoint 故障後又恢復時，位置會跳回 Pinpoint 自己算的值（故障期間它可能沒在追蹤）
        // * 狀態存起來給 isPinpointReady() / getPinpointStatus() / telemetry 用，不再多讀一次
        odometrySource = OdometrySource.LOST;
        pinpointStatus = (gyroType == GyroType.PINPOINT) ? pinpoint.getDeviceStatus() : null;
        if (pinpointStatus == GoBildaPinpointDriver.DeviceStatus.READY) {
            double pinpointXMeters = pinpoint.getPosX(DistanceUnit.METER);
            double pinpointYMeters = pinpoint.getPosY(DistanceUnit.METER);
            if (isFinite(pinpointXMeters) && isFinite(pinpointYMeters)) {
                poseX = pinpointXMeters;
                poseY = pinpointYMeters;
                odometrySource = OdometrySource.PINPOINT;
            }
        }

        // [前版]
        // odometer.updateWithTime(odometryTimer.seconds(), new Rotation2d(heading), getModuleStates());
    }

    /** 這個 loop 的位置來源（Pinpoint / LOST） */
    public OdometrySource getOdometrySource() {
        return odometrySource;
    }

    /** true = 建構子的起始位置來自 Auto（PoseStorage）；false = TeleOpStartConstants */
    public boolean wasStartPoseFromAuto() {
        return startPoseFromAuto;
    }

    /**
     * true = Pinpoint 正常：用 Pinpoint、最近一次狀態 READY、而且這個 loop 的位置真的來自 Pinpoint
     * ! Auto 只能在這個值為 true 時信任位置（沒裝驅動 encoder，沒有備援位置來源）
     */
    public boolean isPinpointReady() {
        return gyroType == GyroType.PINPOINT
                && pinpointStatus == GoBildaPinpointDriver.DeviceStatus.READY
                && odometrySource == OdometrySource.PINPOINT;
    }

    /**
     * Pinpoint 狀態文字（telemetry 顯示掉線原因用）
     * 例："READY"、"FAULT_NO_PODS_DETECTED"、"NOT_USED(IMU)"
     */
    public String getPinpointStatus() {
        // 6-8 沒用 Pinpoint
        if (gyroType != GyroType.PINPOINT) return "NOT_USED(" + gyroType + ")";

        // 6-9 還沒跑過 periodic()
        if (pinpointStatus == null) return "UNKNOWN";

        // 6-10 狀態 READY 但位置讀到 NaN / 無限大（這圈沒採用 Pinpoint 位置）
        if (pinpointStatus == GoBildaPinpointDriver.DeviceStatus.READY
                && odometrySource != OdometrySource.PINPOINT) {
            return "READY_BUT_POSITION_INVALID";
        }
        return pinpointStatus.name();
    }

    // =====================================================================
    // 7. 控制輸出
    // =====================================================================

    /**
     * 以底盤速度開車（不做邊轉邊走補償，等同 dtSec = 0）
     *
     * @param vx            往前速度 (m/s)
     * @param vy            往左速度 (m/s)
     * @param omega         逆時針角速度 (rad/s)
     * @param fieldRelative true = 以場地為準（field-centric）
     */
    public void drive(double vx, double vy, double omega, boolean fieldRelative) {
        drive(vx, vy, omega, fieldRelative, 0.0);
    }

    /**
     * 以底盤速度開車（含邊轉邊走補償，Auto 用）
     *
     * @param vxMps          往前速度 (m/s)；fieldRelative 時是場地 +x
     * @param vyMps          往左速度 (m/s)；fieldRelative 時是場地 +y
     * @param omegaRadPerSec 逆時針角速度 (rad/s)
     * @param fieldRelative  true = 以場地為準（field-centric）
     * @param dtSec          單位 s：這一圈的時間，用來估計這圈中間的朝向
     */
    public void drive(double vxMps, double vyMps, double omegaRadPerSec, boolean fieldRelative, double dtSec) {
        // 7-1 建立底盤速度（field-centric 用 SolversLib ChassisSpeeds 轉成機器人座標）
        // * 座標轉換用「這圈中間的朝向」heading + ω × dt / 2：邊轉邊走時路線才不會往旋轉方向偏
        // * dtSec = 0 時就是目前朝向，跟舊版完全相同
        ChassisSpeeds chassisSpeeds;
        if (fieldRelative) {
            double midHeadingRad = heading + omegaRadPerSec * dtSec / 2.0;
            chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                    vxMps, vyMps, omegaRadPerSec, new Rotation2d(midHeadingRad));
        } else {
            chassisSpeeds = new ChassisSpeeds(vxMps, vyMps, omegaRadPerSec);
        }

        // 7-2 SolversLib 逆運動學換算成各模組狀態後輸出
        setChassisSpeeds(chassisSpeeds);
    }

    /** 以機器人座標的底盤速度開車（自動階段 / 路徑跟隨用） */
    public void setChassisSpeeds(ChassisSpeeds robotRelativeSpeeds) {
        setModuleStates(DriveConstants.kDriveKinematics.toSwerveModuleStates(robotRelativeSpeeds));
    }

    /** 設定四顆模組狀態，順序：FL, FR, BL, BR */
    public void setModuleStates(SwerveModuleState[] desiredStates) {
        // 7-3 任一顆編碼器 FAULT → 四顆全停
        // ! 只停壞掉那顆的話，其他三顆會用未知的合力方向推車
        if (!allEncodersHealthy()) {
            stopModules();
            return;
        }

        // 7-4 用「目前電壓下的可達速度」正規化，再把補償電壓交給模組（模組內：前饋 → × 標稱 / 電壓）
        // ! 先縮再補償：之後每輪功率一定 ≤ 1，不會單輪被 clamp 讓合力方向歪掉
        // * kS = 0、kV = 1 / kPhysicalMax、12 V（或關補償）時：可達速度 = kPhysicalMax，跟舊版相同
        double compVolts = getCompensationVolts();
        double achievableMps = computeAchievableSpeedMps(compVolts);
        SwerveDriveKinematics.normalizeWheelSpeeds(desiredStates, achievableMps);

        // 7-5 四輪平均 |cos(輪向誤差)|，四顆用同一個倍率降速（跟 Pedro 相同）
        // * 角度用這一圈 periodic() 讀到的快取，不會落後一圈
        lastDriveScale = computeAverageAlignmentCos(desiredStates);
        for (int i = 0; i < 4; i++) {
            modules[i].setDesiredState(desiredStates[i], compVolts, lastDriveScale);
        }
    }

    /** 最近一次 setModuleStates() 的四輪平均 |cos|（0 ~ 1，1 = 四輪都對準） */
    public double getDriveScale() {
        return lastDriveScale;
    }

    /** 最近一次讀到的有效電池電壓 (V)，不論有沒有開補償 */
    public double getBatteryVolts() {
        return batteryVolts;
    }

    /** 開 / 關驅動電壓補償（TeleOp 傳 kTeleOpVoltageCompensation；預設為 kAutoVoltageCompensation） */
    public void setVoltageCompensation(boolean enabled) {
        voltageCompensation = enabled;
    }

    /** true = 目前有開驅動電壓補償 */
    public boolean isVoltageCompensationEnabled() {
        return voltageCompensation;
    }

    /** 目前補償電壓下的可達速度 (m/s)：setModuleStates() normalize 用的值 */
    public double getAchievableSpeedMps() {
        return computeAchievableSpeedMps(getCompensationVolts());
    }

    /** 停止所有模組 */
    public void stopModules() {
        for (SwerveModule module : modules) {
            module.stop();
        }
    }

    /**
     * 取得單顆模組（順序：0 FL, 1 FR, 2 BL, 3 BR）
     * * PidfLiveTuner 用：轉向 PIDF 測試跟 heading hold 測試共用同一組模組，調好的 PIDF 才會沿用
     */
    public SwerveModule getModule(int index) {
        return modules[index];
    }

    /** 四顆模組中最大的輪向誤差絕對值 (rad，0 ~ π)，起步對齊用 */
    public double getMaxModuleAngleErrorRad() {
        double maxErrorRad = 0.0;
        for (SwerveModule module : modules) {
            maxErrorRad = Math.max(maxErrorRad, Math.abs(module.getAngleErrorRad()));
        }
        return maxErrorRad;
    }

    /** true = 四顆轉向編碼器都正常 */
    public boolean allEncodersHealthy() {
        for (SwerveModule module : modules) {
            if (!module.isEncoderHealthy()) return false;
        }
        return true;
    }

    // =====================================================================
    // 8. Telemetry 顯示
    // =====================================================================

    /** 取代 SmartDashboard：在 OpMode 的 loop 裡呼叫，再 telemetry.update() */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Gyro", gyroType);
        telemetry.addData("Robot Heading", "%.1f°", getHeadingDegrees());
        telemetry.addData("Robot Location", "x=%.3f m, y=%.3f m（%s）", poseX, poseY, odometrySource);
        if (odometrySource == OdometrySource.LOST) {
            // ! 沒有驅動 encoder 備援，Pinpoint 不能用時位置不會更新
            telemetry.addLine("⚠ 位置停止更新：Pinpoint 不能用（驅動馬達沒有 encoder 備援）");
        }
        telemetry.addData("Battery", "%.2f V（補償%s，可達 %.2f m/s）", batteryVolts,
                voltageCompensation ? "開" : "關", getAchievableSpeedMps());
        if (gyroType == GyroType.PINPOINT) {
            telemetry.addData("Pinpoint", getPinpointStatus());
        }

        // 8-1 編碼器狀態：有 FAULT 就列出是哪幾顆
        StringBuilder faults = new StringBuilder();
        for (SwerveModule module : modules) {
            if (!module.isEncoderHealthy()) faults.append(module.getName()).append(' ');
        }
        telemetry.addData("Encoder", faults.length() == 0
                ? "OK" : "FAULT：" + faults + "（底盤已停止）");
    }

    /** 加上四顆模組的詳細資料（除錯用） */
    public void addModuleTelemetry(Telemetry telemetry) {
        for (SwerveModule module : modules) {
            module.addTelemetry(telemetry);
        }
    }

    // =====================================================================
    // 9. 內部計算
    // =====================================================================

    /** true = 不是 NaN 也不是無限大 */
    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    /** 陀螺儀初始化：依 kUsePinpoint 決定找哪一個，不會兩個都找 */
    private void initGyro(HardwareMap hardwareMap) {
        // 9-1 優先 Pinpoint（只有 kUsePinpoint = true 才會去找）
        if (GyroConstants.kUsePinpoint) {
            pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, GyroConstants.kPinpointName);
            if (pinpoint != null) {
                // 9-1-1 輪型、pod offset、方向（GyroConstants 3-3，跟 Pedro 共用）
                // * 這些決定 Pinpoint 位置準不準（periodic 6-6 會用 Pinpoint 位置）
                pinpoint.setEncoderResolution(GyroConstants.kPinpointPodType);
                pinpoint.setOffsets(GyroConstants.kPinpointXPodOffsetMm,
                        GyroConstants.kPinpointYPodOffsetMm, DistanceUnit.MM);
                pinpoint.setEncoderDirections(GyroConstants.kPinpointXPodDirection,
                        GyroConstants.kPinpointYPodDirection);

                // 9-1-2 不呼叫 resetPosAndIMU()：位置 / 朝向由建構子 4-5 直接設成 TeleOp 起始位置
                // * Pinpoint 上電時會自己校正 IMU，這裡不用再校正
                gyroType = GyroType.PINPOINT;
                return;
            }
        }

        // 9-2 改用 IMU（kUsePinpoint = false，或找不到 Pinpoint）
        imu = hardwareMap.tryGet(IMU.class, GyroConstants.kImuName);
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    GyroConstants.kHubLogoDirection, GyroConstants.kHubUsbDirection)));
            imu.resetYaw();
            gyroType = GyroType.IMU;
            return;
        }

        // 9-3 兩個都沒有：朝向固定為 0（field-centric 和里程計會不準）
        gyroType = GyroType.NONE;
    }

    /** 從陀螺儀讀朝向 (rad) */
    private double readGyroHeading() {
        switch (gyroType) {
            case PINPOINT:
                // * 完整讀取（位置 + 朝向 + 狀態），比只讀朝向多花一點 I2C 時間
                pinpoint.update();
                return SwerveModule.angleWrap(pinpoint.getHeading(AngleUnit.RADIANS));
            case IMU:
                return SwerveModule.angleWrap(
                        imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS) + imuHeadingOffsetRad);
            default:
                return 0.0;
        }
    }

    /** 把陀螺儀的朝向設成指定值 (rad) */
    private void setGyroHeading(double headingRad) {
        switch (gyroType) {
            case PINPOINT:
                pinpoint.setHeading(headingRad, AngleUnit.RADIANS);
                break;
            case IMU:
                // ! 只呼叫 resetYaw() 的話，下一圈讀到的永遠是 0，設定的朝向會被蓋掉
                imu.resetYaw();
                imuHeadingOffsetRad = headingRad;
                break;
            default:
                break;
        }
        heading = (gyroType == GyroType.NONE) ? 0.0 : SwerveModule.angleWrap(headingRad);
    }

    /** 讀電池電壓（每個 loop 一次，不論有沒有開補償） */
    private void updateBatteryVolts() {
        // 9-6-1 讀電壓；讀不到或不合理（NaN / 無限大 / ≤ 0）就沿用上一次的值
        double volts = voltageSensor.getVoltage();
        if (!isFinite(volts) || volts <= 0.0) return;
        batteryVolts = volts;
    }

    /**
     * 四輪平均 |cos(目標輪向 − 目前輪向)|，範圍 0 ~ 1
     * * 只算會出力的模組（速度 ≥ ModuleConstants.kMinDriveSpeedMps）；停止的模組目標角度沒有意義，不列入
     * * 全部都停止時回傳 1（反正不會出力）
     */
    private double computeAverageAlignmentCos(SwerveModuleState[] states) {
        // 9-8-1 加總會出力的模組
        double sum = 0.0;
        int count = 0;
        for (int i = 0; i < 4; i++) {
            if (Math.abs(states[i].speedMetersPerSecond) < ModuleConstants.kMinDriveSpeedMps) continue;
            sum += modules[i].getAlignmentCos(states[i].angle.getRadians());
            count++;
        }

        // 9-8-2 平均
        return count == 0 ? 1.0 : sum / count;
    }

    /** 補償用電壓 (V)：開補償 = 電池電壓；關補償 = 標稱電壓（等於不補償） */
    private double getCompensationVolts() {
        return voltageCompensation ? batteryVolts : DriveConstants.kNominalVoltageVolts;
    }

    /**
     * 指定電壓下的可達速度 (m/s)：功率 1.0 時 kS + kV × v = 電壓 / 標稱電壓 → 解 v
     * ! 電壓極低時可能 ≤ 0，至少當成 kMinAchievableSpeedMps，避免 normalize 除以 0 或負值
     */
    private static double computeAchievableSpeedMps(double compVolts) {
        // 9-7-1 補償後最大功率換算回 12 V 下的功率，扣掉靜摩擦後除以 kV
        double achievableMps = (compVolts / DriveConstants.kNominalVoltageVolts - DriveConstants.kDriveKsPower)
                / DriveConstants.kDriveKvPowerPerMps;

        // 9-7-2 下限保護（NaN 也會落到下限）
        if (!(achievableMps > DriveConstants.kMinAchievableSpeedMps)) {
            return DriveConstants.kMinAchievableSpeedMps;
        }
        return achievableMps;
    }

    // =====================================================================
    // 10. GyroType（陀螺儀種類）、OdometrySource（位置來源）
    // =====================================================================

    public enum GyroType {
        PINPOINT,
        IMU,
        NONE
    }

    /** 位置來源 */
    public enum OdometrySource {
        PINPOINT,        // Pinpoint 兩顆里程計輪
        LOST             // 沒有可用的位置來源，位置停在最後一筆（驅動馬達沒有 encoder）
    }
}
