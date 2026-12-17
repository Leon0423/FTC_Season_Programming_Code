package org.firstinspires.ftc.teamcode.Swerve;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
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

/**
 * FTC 版 Swerve 底盤
 *
 *   四顆 SwerveModule + SolversLib SwerveDriveKinematics（運動學）
 *   + Pinpoint（位置 + 朝向；驅動馬達沒有 encoder，位置只來自 Pinpoint）
 *   繼承 SolversLib 的 SubsystemBase：一般 LinearOpMode 每個 loop 要自己呼叫 periodic()
 *
 * 起始位置（建構子 3-4，不呼叫 resetPosAndIMU 歸零）：
 *   - PoseStorage 有 Auto 存的位置且沒過期 → 從 Auto 結束的位置開始
 *   - 否則 → TeleOpStartConstants
 *
 * 輸出流程（setModuleStates）：
 *   補償電壓 = voltageCompensation ? 電池電壓 : 標稱電壓（TeleOp 關、Auto 開）
 *   可達速度 = (補償電壓 / 標稱電壓 − kS) / kV（至少 kMinAchievableSpeedMps）
 *   normalizeWheelSpeeds(可達速度) → 四輪平均 |cos(輪向誤差)| → 各模組 setDesiredState
 *   模組內：功率 = 前饋(v) × 標稱電壓 / 補償電壓 × 平均 cos
 *   * 平均 cos 跟 Pedro Swerve.applyDrive() 同一種做法：四輪同一個倍率，功率比例不變
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 建構子
 *   3. 朝向 / 位置
 *   4. 控制輸出
 *   5. Telemetry
 *   6. 內部計算
 */
public class SwerveSubsystem extends SubsystemBase {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 模組（順序：FL, FR, BL, BR，跟 kDriveKinematics 一致）
    private final SwerveModule[] modules = new SwerveModule[4];

    // 1-2 Pinpoint、電池電壓
    private final GoBildaPinpointDriver pinpoint;
    private final VoltageSensor voltageSensor;

    // 1-3 這個 loop 讀到的狀態（periodic() 更新）
    private double heading = 0.0;      // 朝向 (rad, -π ~ π)
    private double poseX = 0.0;        // 場地座標 x (m)
    private double poseY = 0.0;        // 場地座標 y (m)
    private double batteryVolts;       // 單位 V

    // 1-4 電壓補償（預設 Auto 的設定；TeleOp 用 setVoltageCompensation() 改）
    private boolean voltageCompensation = DriveConstants.kAutoVoltageCompensation;

    private boolean startPoseFromAuto; // true = 建構子用了 PoseStorage（Auto 結束的位置）

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public SwerveSubsystem(HardwareMap hardwareMap) {
        // 2-1 Bulk read 自動快取，減少每個 loop 的讀取時間
        enableBulkRead(hardwareMap);

        // 2-2 建立四顆模組
        for (int i = 0; i < 4; i++) {
            modules[i] = new SwerveModule(hardwareMap, DriveConstants.kAllPods[i]);
        }

        // 2-3 Pinpoint：輪型、pod offset、方向（GyroConstants，跟 Pedro 共用）
        // * 不呼叫 resetPosAndIMU()：Pinpoint 上電時會自己校正 IMU，位置由 2-5 直接設定
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, GyroConstants.kPinpointName);
        pinpoint.setEncoderResolution(GyroConstants.kPinpointPodType);
        pinpoint.setOffsets(GyroConstants.kPinpointXPodOffsetMm,
                GyroConstants.kPinpointYPodOffsetMm, DistanceUnit.MM);
        pinpoint.setEncoderDirections(GyroConstants.kPinpointXPodDirection,
                GyroConstants.kPinpointYPodDirection);

        // 2-4 電壓感測器（跟 Pedro 一樣取第一個），先讀一次
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        batteryVolts = DriveConstants.kNominalVoltageVolts;
        readBatteryVolts();

        // 2-5 起始位置：Auto 存的位置沒過期就用它，否則用 TeleOp 起始位置
        // ! consume() 取出後就清掉：任何 OpMode 建立 SwerveSubsystem 都會用掉這筆存值
        Pose2d autoEndPose = TeleOpStartConstants.kUseAutoEndPose
                ? PoseStorage.consume(TeleOpStartConstants.kAutoPoseValidSec) : null;
        startPoseFromAuto = autoEndPose != null;
        if (startPoseFromAuto) {
            resetOdometry(autoEndPose);
        } else {
            // * in / deg → m / rad 只在這裡換算一次
            resetOdometry(new Pose2d(
                    DistanceUnit.INCH.toMeters(TeleOpStartConstants.kStartXInches),
                    DistanceUnit.INCH.toMeters(TeleOpStartConstants.kStartYInches),
                    new Rotation2d(Math.toRadians(TeleOpStartConstants.kStartHeadingDeg))));
        }
    }

    // =====================================================================
    // 3. 朝向 / 位置
    // =====================================================================

    /**
     * 每個 loop 呼叫一次（在 drive 之前）：讀四顆轉向編碼器、Pinpoint、電池電壓
     */
    @Override
    public void periodic() {
        // 3-1 每顆模組讀一次轉向編碼器，後面的控制都用這次的快取
        for (SwerveModule module : modules) {
            module.update();
        }

        // 3-2 Pinpoint 完整讀取（位置 + 朝向）
        pinpoint.update();
        heading = SwerveModule.angleWrap(pinpoint.getHeading(AngleUnit.RADIANS));
        poseX = pinpoint.getPosX(DistanceUnit.METER);
        poseY = pinpoint.getPosY(DistanceUnit.METER);

        // 3-3 電池電壓只在有開補償時每圈讀（電壓沒有 bulk 快取，每讀一次就是一個 Hub 命令）
        // * TeleOp 關補償，電壓只在 addTelemetry() 讀
        if (voltageCompensation) readBatteryVolts();
    }

    /** 機器人朝向 (rad, -π ~ π，逆時針為正)，為 periodic() 讀到的值 */
    public double getHeading() {
        return heading;
    }

    /** 目前位置（單位 m / rad） */
    public Pose2d getPose() {
        return new Pose2d(poseX, poseY, new Rotation2d(heading));
    }

    /** 重設位置與朝向（單位 m / rad），Pinpoint 一起設，不然下一圈會被舊位置蓋掉 */
    public void resetOdometry(Pose2d pose) {
        pinpoint.setPosX(pose.getX(), DistanceUnit.METER);
        pinpoint.setPosY(pose.getY(), DistanceUnit.METER);
        setHeading(pose.getRotation().getRadians());
        poseX = pose.getX();
        poseY = pose.getY();
    }

    /**
     * 把目前朝向設成駕駛視角 kDriverForwardHeadingRad（TeleOp A 鍵）
     * 代表「車頭現在朝駕駛手的前方」
     */
    public void resetDriverForward() {
        setHeading(TeleOpStartConstants.kDriverForwardHeadingRad);
    }

    /** true = 建構子的起始位置來自 Auto（PoseStorage）；false = TeleOpStartConstants */
    public boolean wasStartPoseFromAuto() {
        return startPoseFromAuto;
    }

    /** Pinpoint 狀態文字（telemetry 用），例："READY" */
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
     * @param dtSec          單位 s：這一圈的時間，用來估計這圈中間的朝向（0 = 不補償）
     */
    public void drive(double vxMps, double vyMps, double omegaRadPerSec, boolean fieldRelative, double dtSec) {
        // 4-1 建立底盤速度
        // * field-centric 用「這圈中間的朝向」heading + ω × dt / 2：邊轉邊走時路線才不會往旋轉方向偏
        ChassisSpeeds chassisSpeeds = fieldRelative
                ? ChassisSpeeds.fromFieldRelativeSpeeds(vxMps, vyMps, omegaRadPerSec,
                        new Rotation2d(heading + omegaRadPerSec * dtSec / 2.0))
                : new ChassisSpeeds(vxMps, vyMps, omegaRadPerSec);

        // 4-2 逆運動學換算成各模組狀態後輸出
        setModuleStates(DriveConstants.kDriveKinematics.toSwerveModuleStates(chassisSpeeds));
    }

    /** 設定四顆模組狀態，順序：FL, FR, BL, BR */
    public void setModuleStates(SwerveModuleState[] desiredStates) {
        // 4-3 用「目前電壓下的可達速度」正規化
        // ! 先縮再補償：之後每輪功率一定 ≤ 1，不會單輪被 clamp 讓合力方向歪掉
        double compVolts = voltageCompensation ? batteryVolts : DriveConstants.kNominalVoltageVolts;
        SwerveDriveKinematics.normalizeWheelSpeeds(desiredStates, computeAchievableSpeedMps(compVolts));

        // 4-4 四輪平均 |cos(輪向誤差)|，四顆用同一個倍率降速（跟 Pedro 相同）
        double voltageScale = DriveConstants.kNominalVoltageVolts / compVolts;
        double driveScale = computeAverageAlignmentCos(desiredStates);
        for (int i = 0; i < 4; i++) {
            modules[i].setDesiredState(desiredStates[i], voltageScale, driveScale);
        }
    }

    /** 開 / 關驅動電壓補償（TeleOp 傳 kTeleOpVoltageCompensation；預設為 kAutoVoltageCompensation） */
    public void setVoltageCompensation(boolean enabled) {
        voltageCompensation = enabled;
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

    /**
     * 取得單顆模組（順序：0 FL, 1 FR, 2 BL, 3 BR）
     * * PidfLiveTuner 用：轉向 PIDF 測試跟 heading hold 測試共用同一組模組
     */
    public SwerveModule getModule(int index) {
        return modules[index];
    }

    // =====================================================================
    // 5. Telemetry
    // =====================================================================

    /** 在 OpMode 的 loop 裡呼叫，再 telemetry.update() */
    public void addTelemetry(Telemetry telemetry) {
        // * 關補償時電壓不在 periodic() 讀，顯示前才讀一次
        if (!voltageCompensation) readBatteryVolts();
        telemetry.addData("Heading", "%.1f°", Math.toDegrees(heading));
        telemetry.addData("Pose", "x=%.3f m, y=%.3f m", poseX, poseY);
        telemetry.addData("Battery", "%.2f V（補償%s）", batteryVolts, voltageCompensation ? "開" : "關");
    }

    // =====================================================================
    // 6. 內部計算
    // =====================================================================

    /** Bulk read 自動快取（Pedro Constants 與測試 OpMode 也用這個） */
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
        double volts = voltageSensor.getVoltage();
        if (volts > 0.0) batteryVolts = volts;
    }

    /** 把 Pinpoint 的朝向設成指定值 (rad) */
    private void setHeading(double headingRad) {
        pinpoint.setHeading(headingRad, AngleUnit.RADIANS);
        heading = SwerveModule.angleWrap(headingRad);
    }

    /**
     * 四輪平均 |cos(目標輪向 − 目前輪向)|，範圍 0 ~ 1
     * * 只算會出力的模組（速度 ≥ kMinDriveSpeedMps）；全部都停止時回傳 1
     */
    private double computeAverageAlignmentCos(SwerveModuleState[] states) {
        double sum = 0.0;
        int count = 0;
        for (int i = 0; i < 4; i++) {
            if (Math.abs(states[i].speedMetersPerSecond) < ModuleConstants.kMinDriveSpeedMps) continue;
            sum += modules[i].getAlignmentCos(states[i].angle.getRadians());
            count++;
        }
        return count == 0 ? 1.0 : sum / count;
    }

    /**
     * 指定電壓下的可達速度 (m/s)：功率 1.0 時 kS + kV × v = 電壓 / 標稱電壓 → 解 v
     * ! 電壓極低時可能 ≤ 0，至少當成 kMinAchievableSpeedMps，避免 normalize 除以 0 或負值
     */
    private static double computeAchievableSpeedMps(double compVolts) {
        double achievableMps = (compVolts / DriveConstants.kNominalVoltageVolts - DriveConstants.kDriveKsPower)
                / DriveConstants.kDriveKvPowerPerMps;
        return Math.max(achievableMps, DriveConstants.kMinAchievableSpeedMps);
    }
}
