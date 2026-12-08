package org.firstinspires.ftc.teamcode.Swerve;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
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
 *   + 陀螺儀（Pinpoint 或 IMU）+ 里程計（Pinpoint 里程計輪優先，輪子 encoder 備援）
 *   繼承 SolversLib 的 SubsystemBase：
 *     - 用 CommandOpMode 時，CommandScheduler 會自動呼叫 periodic()
 *     - 用一般 LinearOpMode 時，OpMode 每個 loop 要自己呼叫 periodic()
 *
 *   里程計（位置來源）：
 *     - Pinpoint 正常（READY）→ 用 Pinpoint 兩顆里程計輪的位置（輪子打滑也不受影響）
 *     - 用 IMU、或 Pinpoint 里程計輪故障 → 用自己寫的輪子 encoder 推算（各模組行走距離 + 輪子角度）
 *   不使用 SwerveDriveOdometry，前一版的程式以註解保留，標示 [前版]。
 *
 * 陀螺儀選擇（GyroConstants.kUsePinpoint）：
 *   true  → 只找 Pinpoint；找不到才去找 IMU
 *   false → 只找 IMU，不會去找 Pinpoint
 *
 * 檔案分區：
 *   1. 欄位：模組
 *   2. 欄位：陀螺儀
 *   3. 欄位：里程計
 *   4. 建構子
 *   5. 陀螺儀 / 朝向
 *   6. 里程計
 *   7. 控制輸出
 *   8. Telemetry 顯示
 *   9. 內部計算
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
    private final double[] lastDrivePositions = new double[4]; // 上一次各模組行走距離 (m)
    private OdometrySource odometrySource = OdometrySource.WHEEL_ENCODERS; // 這個 loop 的位置來源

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

        // 4-4 里程計從 (0, 0, 0) 開始
        resetOdometry(0.0, 0.0, 0.0);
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

    /** 把目前朝向設為 0（例如 TeleOp 按鍵重設 field-centric 前方） */
    public void zeroHeading() {
        setGyroHeading(0.0);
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

        // 6-2 位置歸位，記下目前各模組距離當作新的起點
        poseX = xMeters;
        poseY = yMeters;
        if (gyroType == GyroType.PINPOINT) {
            // * Pinpoint 的位置也要一起設，不然下一個 loop 會被 Pinpoint 的舊位置蓋掉
            pinpoint.setPosX(xMeters, DistanceUnit.METER);
            pinpoint.setPosY(yMeters, DistanceUnit.METER);
        }
        for (int i = 0; i < 4; i++) {
            lastDrivePositions[i] = modules[i].getDrivePositionMeters();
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
        // 6-3-0 每顆模組讀一次轉向編碼器（含合理檢查），後面的里程計和控制都用這次的快取
        for (SwerveModule module : modules) {
            module.update();
        }

        // 6-3 讀陀螺儀（Pinpoint 會連位置一起讀）
        double lastHeading = heading;
        double newHeadingRad = readGyroHeading();
        // ! 陀螺儀斷線 / 讀取失敗可能回傳 NaN，算出來的輪子功率也會是 NaN，這筆丟掉沿用上一筆
        if (isFinite(newHeadingRad)) {
            heading = newHeadingRad;
        }

        // 6-4 輪子 encoder 里程計：每個 loop 都算，Pinpoint 故障時才能從最後位置無縫接手
        updateOdometry(lastHeading, heading);

        // 6-5 Pinpoint 里程計輪正常 → 位置改用 Pinpoint（覆蓋 6-4 的結果）
        // ! Pinpoint 故障後又恢復時，位置會跳回 Pinpoint 自己算的值（故障期間它可能沒在追蹤）
        odometrySource = OdometrySource.WHEEL_ENCODERS;
        if (gyroType == GyroType.PINPOINT
                && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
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

    // =====================================================================
    // 7. 控制輸出
    // =====================================================================

    /**
     * 以底盤速度開車
     *
     * @param vx            往前速度 (m/s)
     * @param vy            往左速度 (m/s)
     * @param omega         逆時針角速度 (rad/s)
     * @param fieldRelative true = 以場地為準（field-centric）
     */
    public void drive(double vx, double vy, double omega, boolean fieldRelative) {
        // 7-1 建立底盤速度（field-centric 用 SolversLib ChassisSpeeds 轉成機器人座標）
        ChassisSpeeds chassisSpeeds = fieldRelative
                ? ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, getRotation2d())
                : new ChassisSpeeds(vx, vy, omega);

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

        SwerveDriveKinematics.normalizeWheelSpeeds(desiredStates, DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        for (int i = 0; i < 4; i++) {
            modules[i].setDesiredState(desiredStates[i]);
        }
    }

    /** 停止所有模組 */
    public void stopModules() {
        for (SwerveModule module : modules) {
            module.stop();
        }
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
        if (gyroType == GyroType.PINPOINT) {
            telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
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
                // 9-1-1 輪型、pod offset、方向（GyroConstants 3-2-1，跟 Pedro 共用）
                // * 這些決定 Pinpoint 位置準不準（periodic 6-5 會用 Pinpoint 位置）
                pinpoint.setEncoderResolution(GyroConstants.kPinpointPodType);
                pinpoint.setOffsets(GyroConstants.kPinpointXPodOffsetMm,
                        GyroConstants.kPinpointYPodOffsetMm, DistanceUnit.MM);
                pinpoint.setEncoderDirections(GyroConstants.kPinpointXPodDirection,
                        GyroConstants.kPinpointYPodDirection);

                // 9-1-2 重新校正 IMU 並歸零位置，此時機器人要靜止
                pinpoint.resetPosAndIMU();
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

    /** Swerve 里程計：用各模組行走距離 + 輪子角度推算位移 */
    private void updateOdometry(double lastHeading, double currentHeading) {
        // 9-4 機器人座標下的平均位移
        double robotDx = 0.0;
        double robotDy = 0.0;
        for (int i = 0; i < 4; i++) {
            double position = modules[i].getDrivePositionMeters();
            double delta = position - lastDrivePositions[i];
            lastDrivePositions[i] = position;

            double angle = modules[i].getTurningPosition();
            robotDx += delta * Math.cos(angle);
            robotDy += delta * Math.sin(angle);
        }
        robotDx /= 4.0;
        robotDy /= 4.0;

        // 9-5 用兩次朝向的中間值轉到場地座標
        double midHeading = lastHeading + SwerveModule.angleWrap(currentHeading - lastHeading) / 2.0;
        double cos = Math.cos(midHeading);
        double sin = Math.sin(midHeading);
        poseX += robotDx * cos - robotDy * sin;
        poseY += robotDx * sin + robotDy * cos;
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
        WHEEL_ENCODERS   // 四顆驅動輪 encoder + 輪子角度推算
    }
}
