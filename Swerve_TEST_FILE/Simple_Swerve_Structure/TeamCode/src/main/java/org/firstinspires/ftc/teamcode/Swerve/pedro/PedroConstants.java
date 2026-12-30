package org.firstinspires.ftc.teamcode.Swerve.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.PathSegment;
import com.pedropathing.paths.PathTracker;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.revhub.drivetrains.Swerve;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.drivetrains.SwervePod;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;

import java.util.List;
import java.util.Map;

/**
 * Pedro Pathing 設定：Follower = 定位（Pinpoint）+ 底盤（Swerve）+ 演算法（Foresight）
 * ! 自動 OpMode 裡不要再建 SwerveSubsystem：它會搶 Pinpoint，還會改掉目前的位置
 */
public class PedroConstants {

    // =====================================================================
    // 1. 定位：Pinpoint
    // =====================================================================

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(GyroConstants.kPinpointName);
        c.podType.set(GyroConstants.kPinpointPodType);
        c.xPodOffset.set(GyroConstants.kPinpointXPodOffsetMm);
        c.yPodOffset.set(GyroConstants.kPinpointYPodOffsetMm);
        c.xPodDirection.set(GyroConstants.kPinpointXPodDirection);
        c.yPodDirection.set(GyroConstants.kPinpointYPodDirection);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        // ! offset 單位跟著 GyroConstants 用 mm；Pedro 其他距離仍是 in
        c.offsetUnits.set(DistanceUnit.MM);
    });

    // =====================================================================
    // 2. 底盤：Swerve
    // =====================================================================

    // ! 改成 X_LOCK（停車時輪子排成 X）後，自然減速度會變，3-1 要重新量
    public static SwerveConfig swerveConfig = new SwerveConfig(c -> {
        c.voltageCompensation.set(false);   // 電壓補償由 CompensatedSwerve 做，這裡開啟會補償兩次
        c.zeroPowerBehavior.set(SwerveConfig.ZeroPowerBehavior.IGNORE_ANGLE_CHANGES);   // 停車時保持輪向
    });

    // =====================================================================
    // 3. 演算法：Foresight
    // =====================================================================

    // 3-1 要調的數字：現在是起始值，照調參網頁「Pedro」那一章做完後替換
    // 3-1-0 車子本身的能力：用量的，量到多少就填多少
    public static final double kMaxSpeedInPerSec = 52.1;        // TODO: 全速能跑多快，單位 in/s（網頁「最高速與滑行」會量）
    public static final double kNaturalDecelInPerSec2 = 145.8;   // TODO: 放掉油門後慢下來的減速度，單位 in/s²（網頁「最高速與滑行」會量）
    public static final double kBrakeDelaySec = 0.101;          // TODO: 前進煞車的延遲，單位 s，不能是 0（網頁「煞車距離」會量）
    public static final double kBrakeDecelInPerSec2 = 180.0;     // TODO: 前進煞車的減速度，單位 in/s²（網頁「煞車距離」會量）
    public static final double kTurnBrakeDelaySec = 0.072;      // TODO: 旋轉煞車的延遲，單位 s（網頁「煞車距離」會量）
    public static final double kTurnBrakeDecelRadPerSec2 = 75.1;   // TODO: 旋轉煞車的減速度，單位 rad/s²（網頁「煞車距離」會量）
    public static final double kTranslationP = 0.3;             // TODO: 偏 1 in 用多少功率拉回來，單位 power/in（測試「跟到點、停穩」試）
    // ! kHeadingP 太大輪子會左右抖：伺服轉輪子約慢 0.1 s，車頭修太兇就來回擺
    // ! 但不能只看模擬就調小：1.5 比較不抖，可是全速過急彎會衝過終點 20 cm 以上，要用實車試
    public static final double kHeadingP = 3.6;                 // TODO: 歪 1 rad 用多少功率轉回來，單位 power/rad（測試「跟到點、停穩」試）

    // 3-1-1 Foresight 選項：下面都是官方預設值
    public static final double kHeadingDriveRatio = 0.5;                  // 轉車頭與前進誰優先，範圍 0 ~ 1，越大越先轉車頭
    public static final boolean kBrakeAtEnd = true;                       // true = 到終點前主動煞車
    public static final double kTranslationalDeviationToleranceIn = 2.5;  // 偏離超過這個就先修位置
    public static final double kHeadingDeviationToleranceDeg = 11.25;     // 單位 deg，範圍 0 ~ 180：歪超過這個就先修車頭
    public static final boolean kCosineScale = false;                     // true = 偏離超過容許值 2 倍時，先停止前進、只做修正

    // 3-2 煞車相信幾成（鎖死，不調）
    private static final double kBrakeTrust = 0.65;

    // 3-3 交給 Pedro
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // 3-3-2 沿路線的功率由 PathForesight.drive() 算，這兩個只是 Pedro 規定要填
        c.brake.set(Controller.proportional(0.0));
        c.coast.set(Controller.proportional(0.0));
        // ! 預設會在還沒走到轉角時就跳到下一段，90° 轉角會切掉 14 cm
        c.pathSkip.set(false);

        // 3-3-4 怎樣算到點（鎖死，不調）：三個誤差都夠小，或在終點附近超過 0.3 s
        c.translationalConstraint.set(0.5);              // 單位 in
        c.headingConstraint.set(Math.toRadians(2.0));
        c.velocityConstraint.set(2.0);                   // 單位 in/s
        c.timeoutConstraint.set(300.0);                  // 單位 ms

        // ! 3-3-5 Pedro 會把前後、左右的煞車功率分開限制在 0.2（給 mecanum 用）：swerve 斜著走時合力會歪掉，輪子跟著轉向側面
        // * 所以放開，煞車上限改由 PathForesight 沿路線限制
        c.maxBrakingPower.set(1.0);
    });

    // =====================================================================
    // 4. 工廠方法
    // =====================================================================

    /** 完整 Follower：自動 OpMode 用這個 */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap), createAlgorithm());
    }

    /** 演算法：用 3-1 的常數 */
    public static Algorithm createAlgorithm() {
        return createAlgorithm(new Gains());
    }

    /** 演算法：指定 3-1 的數字（調參網頁與模擬器用） */
    public static Algorithm createAlgorithm(Gains gains) {
        // ! 設定是 static，上一個 OpMode 改過的值會留著，所以每次都要重新設定
        foresightConfig.forwardTranslational.set(Controller.proportional(gains.translationP));
        foresightConfig.strafeTranslational.set(Controller.proportional(gains.translationP));
        foresightConfig.headingFeedback.set(Controller.proportional(gains.headingP));
        foresightConfig.maxAchievableForwardVelocity.set(gains.maxSpeedInPerSec);
        foresightConfig.maxAchievableStrafeVelocity.set(gains.maxSpeedInPerSec);
        foresightConfig.naturalForwardDeceleration.set(gains.naturalDecelInPerSec2);
        foresightConfig.naturalStrafeDeceleration.set(gains.naturalDecelInPerSec2);
        // ! 延遲不能是 0：剛好停在終點上時 Pedro 會算出 NaN 功率
        double delaySec = Math.max(0.005, kBrakeTrust * gains.brakeDelaySec);
        double quadratic = kBrakeTrust * 0.5 / gains.brakeDecelInPerSec2;
        foresightConfig.linearBrakeCoefficients.set(Matrix.diag(delaySec, delaySec));
        foresightConfig.quadraticBrakeCoefficients.set(Matrix.diag(quadratic, quadratic));
        foresightConfig.headingBrakeCoefficients.set(
                Vector2D.cartesian(
                        kBrakeTrust * gains.turnBrakeDelaySec, kBrakeTrust * 0.5 / gains.turnBrakeDecelRadPerSec2));
        foresightConfig.maxPathSpeed.set(ForesightConfig.Constraint.NONE);
        foresightConfig.headingDriveRatio.set(kHeadingDriveRatio);
        foresightConfig.brakeAtEnd.set(kBrakeAtEnd);
        foresightConfig.translationalDeviationTolerance.set(kTranslationalDeviationToleranceIn);
        foresightConfig.headingDeviationTolerance.set(Math.toRadians(kHeadingDeviationToleranceDeg));
        foresightConfig.cosineScale.set(kCosineScale);
        return new PathForesight(foresightConfig, gains);
    }

    /**
     * 定位器：Pinpoint + 兩顆里程計輪，外面包壞讀保護
     * ! 建立時會校正 IMU（約 0.5 s），車子要靜止不動
     */
    public static SafePinpoint createLocalizer(HardwareMap hardwareMap) {
        return new SafePinpoint(hardwareMap);
    }

    /** 底盤：四顆自己的 SwerveModule 包成 SwerveModulePod，交給 Pedro 的 Swerve */
    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        SwerveSubsystem.enableBulkRead(hardwareMap);
        SwerveModule[] modules = new SwerveModule[4];
        for (int i = 0; i < 4; i++) modules[i] = new SwerveModule(hardwareMap, DriveConstants.kAllPods[i]);
        return createDrivetrain(hardwareMap, modules);
    }

    /**
     * 底盤：用已經建好的四顆模組，順序 FL, FR, BL, BR（調參網頁用）
     * ! 同一個 OpMode 不能替同一顆輪子建兩個 SwerveModule：各自記的「上次寫入功率」會對不上，停車指令會被略過
     */
    public static Drivetrain createDrivetrain(HardwareMap hardwareMap, SwerveModule[] modules) {
        return new CompensatedSwerve(hardwareMap,
                pod(modules[0], 0), pod(modules[1], 1), pod(modules[2], 2), pod(modules[3], 3));
    }

    // =====================================================================
    // 5. 工具方法
    // =====================================================================

    /** 把一顆模組包成 Pedro 的 pod */
    private static SwerveModulePod pod(SwerveModule module, int index) {
        double forwardIn = DistanceUnit.METER.toInches(DriveConstants.kWheelXMeters[index]);
        double leftIn = DistanceUnit.METER.toInches(DriveConstants.kWheelYMeters[index]);
        // ! Pedro 的 pod 位置 y 是往「右」為正，所以取負號（說明見 SwerveModulePod）
        return new SwerveModulePod(module, Vector2D.cartesian(forwardIn, -leftIn));
    }

    // =====================================================================
    // 6. 內部類別
    // =====================================================================

    /** Gains：3-1 的數字，一開始就是常數 */
    public static final class Gains {
        public double translationP = kTranslationP;                       // 單位 power/in
        public double headingP = kHeadingP;                               // 單位 power/rad
        public double ksPower = DriveConstants.kDriveKsPower;
        public double maxSpeedInPerSec = kMaxSpeedInPerSec;
        public double naturalDecelInPerSec2 = kNaturalDecelInPerSec2;
        public double brakeDelaySec = kBrakeDelaySec;
        public double brakeDecelInPerSec2 = kBrakeDecelInPerSec2;
        public double turnBrakeDelaySec = kTurnBrakeDelaySec;
        public double turnBrakeDecelRadPerSec2 = kTurnBrakeDecelRadPerSec2;
    }

    /**
     * SafePinpoint：Pinpoint 壞讀保護
     * ! I2C 讀失敗時 Pinpoint 會回報位置 (0, 0, 0)，直接用的話 Pedro 會以為車子瞬間跳回原點而亂衝
     * ! 斷線過就不會自己恢復：Pinpoint 斷電後位置、offset、方向設定都會消失，接好線也要重新按 INIT
     */
    public static final class SafePinpoint implements Localizer {
        private final GoBildaPinpointDriver pinpoint;
        private final PinpointLocalizer inner;
        private final SwerveSubsystem.HubHeading hubHeading;   // null = 沒有選用 Control Hub 的 IMU
        private MotionState lastGood;    // 上一筆正常的位置與速度
        private long lastGoodNanos;
        private boolean lastReadOk;      // true = 上一圈正常
        private boolean everReady;       // true = 曾經正常過
        private boolean lost;            // true = 斷線過

        private SafePinpoint(HardwareMap hardwareMap) {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, GyroConstants.kPinpointName);
            inner = new PinpointLocalizer(hardwareMap, localizerConfig);
            hubHeading = SwerveSubsystem.HubHeading.createIfEnabled(hardwareMap);
            keepReading();
        }

        @Override
        public void update() {
            inner.update();
            if (hubHeading != null) hubHeading.update();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();   // 讀快取，不會多一次 I2C
            // ! 只接受 READY：里程輪線掉了（FAULT_X / Y_POD）位置就不會動，自動會一直往前衝
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                everReady = true;
                if (!lost) keepReading();
                return;
            }
            if (lastReadOk) lastGoodNanos = SwerveModule.nanoClock.getAsLong();
            lastReadOk = false;
            boolean booting = !everReady && status == GoBildaPinpointDriver.DeviceStatus.CALIBRATING;
            if (isLost() && !booting) lost = true;
        }

        private void keepReading() {
            lastGood = inner.state();
            if (hubHeading != null && hubHeading.isOk()) {
                lastGood = MotionState.ofVelocity(
                        lastGood.pose().withHeading(hubHeading.getHeadingRad()), lastGood.velocity());
            }
            lastGoodNanos = SwerveModule.nanoClock.getAsLong();
            lastReadOk = true;
        }

        @Override
        public MotionState state() {
            return lastGood;
        }

        @Override
        public void setPose(Pose pose) {
            inner.setPose(pose);
            if (hubHeading != null) hubHeading.setHeadingRad(pose.heading());
            lastGood = lastGood.withPose(pose);
        }

        @Override
        public void reset() {
            inner.reset();
        }

        /** true = 連續讀不到太久，或曾經斷線過：位置已經不能相信，要停車 */
        public boolean isLost() {
            return lost || (SwerveModule.nanoClock.getAsLong() - lastGoodNanos) / 1e9 > GyroConstants.kPoseLostSec;
        }

        /** Pinpoint 狀態文字（telemetry 用），正常是 "READY" */
        public String statusText() {
            return pinpoint.getDeviceStatus()
                    + (hubHeading != null && !hubHeading.isOk() ? "\n" + SwerveSubsystem.HubHeading.kLostMessage : "");
        }
    }

    /**
     * SwerveModulePod：把自己的 SwerveModule 包成 Pedro Pathing 的 SwervePod
     * ! 官方範例寫 y 往左為正，跟 3.0.2 的程式相反；照抄的話純旋轉時四輪會朝外、車子不會轉
     */
    private static final class SwerveModulePod implements SwervePod {

        // 6-1 小功率保持輪向（鎖死，不調）
        private static final double kLowPower = 0.15;                                      // 單位 power，範圍 0 ~ 1
        private static final double kSameDirectionCos = Math.cos(Math.toRadians(35.0));    // 相差 35° 以內算同方向

        // 6-2 模組與狀態
        private final SwerveModule module;
        private final Vector2D offset;       // 模組相對車子中心的位置 (in)
        private double targetRad;
        private boolean steerOnly = false;   // true = 只轉輪子、不出力
        private double rollForward, rollLeft;   // 單位 power，這顆輪子沿路線該有的地面速度
        private DcMotor.ZeroPowerBehavior zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT;

        public SwerveModulePod(SwerveModule module, Vector2D offset) {
            this.module = module;
            this.offset = offset;
            targetRad = module.getAngleRad();
        }

        /** 目前輪向（Pedro 慣例，rad） */
        @Override
        public double getAngle() {
            module.update();
            return SwerveMath.angleWrapRad(module.getAngleRad() + Math.PI / 2.0);
        }

        @Override
        public void move(double targetAngleRad, double drivePower, boolean ignoreAngleChanges) {
            module.setZeroPowerBehavior(zeroPowerBehavior);

            // 6-3 Pedro 算出 NaN 時當成停車
            // ! NaN 傳進轉向控制器後會一直留著，那顆輪子就再也不會轉
            if (Double.isNaN(targetAngleRad) || Double.isNaN(drivePower)) {
                module.setDesiredPower(targetRad, 0.0, true);
                return;
            }

            // 6-4 輪向：前後看「車速與命令取大的」，左右看命令
            // ! 不能只看命令：減速時前進功率接近 0，只剩很小的橫向、旋轉修正，
            // ! 輪子會在車子還很快時轉到側面，橫著刮地煞車、車頭被甩歪
            double commandRad = SwerveMath.angleWrapRad(targetAngleRad - Math.PI / 2.0);
            double rollPower = Math.hypot(rollForward, rollLeft);
            double rollRad = rollPower > 1e-6 ? Math.atan2(rollLeft, rollForward) : commandRad;
            double alongRoll = drivePower * Math.cos(commandRad - rollRad);
            double acrossRoll = drivePower * Math.sin(commandRad - rollRad);
            if (Math.abs(alongRoll) < rollPower) alongRoll = rollPower;
            double wantedPower = Math.hypot(alongRoll, acrossRoll);
            double newTargetRad = wantedPower > 1e-6
                    ? SwerveMath.angleWrapRad(rollRad + Math.atan2(acrossRoll, alongRoll)) : commandRad;

            // 6-5 停車，或又慢又小力而且差不多同方向 → 不換輪向
            boolean sameDirection = Math.abs(Math.cos(newTargetRad - targetRad)) > kSameDirectionCos;
            if (!ignoreAngleChanges && (steerOnly || wantedPower >= kLowPower || !sameDirection)) targetRad = newTargetRad;
            drivePower = steerOnly ? 0.0 : drivePower * Math.cos(commandRad - targetRad);
            module.setDesiredPower(targetRad, drivePower, ignoreAngleChanges);
        }

        /** 車子沿路線的速度（車身座標，in/s、rad/s）→ 這顆輪子的地面速度 */
        private void setRobotVelocity(Twist velocity) {
            double powerPerInPerSec = DistanceUnit.INCH.toMeters(DriveConstants.kDriveKvPowerPerMps);
            rollForward = (velocity.vx + velocity.omega * offset.y()) * powerPerInPerSec;   // offset.y 往右為正
            rollLeft = (velocity.vy + velocity.omega * offset.x()) * powerPerInPerSec;
        }

        @Override
        public void setToFloat() {
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT;
        }

        @Override
        public void setToBreak() {
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE;
        }

        @Override
        public String name() {
            return module.getName();
        }

        @Override
        public Vector2D getOffset() {
            return offset;
        }

        /** 編碼器的 offset 與方向 SwerveModule 已經處理，這裡只把角度包到 -π ~ π */
        @Override
        public double adjustThetaForEncoder(double wheelTheta) {
            return SwerveMath.angleWrapRad(wheelTheta);
        }

        @Override
        public Map<String, Object> debug() {
            return module.getDebugMap();
        }
    }

    /** CompensatedSwerve：Pedro 的 Swerve 加上四件事 */
    public static final class CompensatedSwerve extends Swerve {
        private final VoltageSensor battery;
        private double volts;            // 單位 V，最近一次讀到的電壓
        private double scale;            // 標稱電壓 / 目前電壓
        private long readNanos;          // 上次讀電壓的時間

        private final SwerveModulePod[] pods;
        private boolean aligning = false;   // true = 還沒出發
        private long alignStartNanos;       // 開始對輪的時間
        private static final Twist kNotMoving = new Twist(0.0, 0.0, 0.0);
        private Twist velocity = kNotMoving;   // 車身座標的車速 (in/s、rad/s)，PathForesight 每圈給

        private CompensatedSwerve(HardwareMap hardwareMap, SwerveModulePod... pods) {
            super(hardwareMap, swerveConfig, pods);
            this.pods = pods;
            battery = hardwareMap.voltageSensor.iterator().next();
            readVoltage();
        }

        @Override
        public void applyDrive(DrivePowers powers) {
            getBatteryVolts();   // 太久沒讀才會真的去讀
            // ! 平移最多放大到 1（Pedro 之後只夾平移、不夾旋轉），否則低電壓全速時只有旋轉會變大
            double move = Math.hypot(powers.forward(), powers.strafe());
            double limited = move > 0.0 ? Math.min(scale, Math.max(1.0, 1.0 / move)) : scale;
            for (SwerveModulePod pod : pods) {
                pod.steerOnly = aligning;
                pod.setRobotVelocity(velocity);
            }
            velocity = kNotMoving;   // 只用一圈：不走路徑、直接給功率的測試沒有車速，不能沿用舊的
            super.applyDrive(new DrivePowers(
                    powers.forward() * limited, powers.strafe() * limited, powers.turn() * limited));
            if (aligning) aligning = !wheelsAligned()
                    && (SwerveModule.nanoClock.getAsLong() - alignStartNanos) / 1e9 < ModuleConstants.kStartAlignMaxSec;
        }

        /** true = 開始「先對輪」，對準或等太久會自己結束 */
        private void setAligning(boolean enabled) {
            aligning = enabled;
            alignStartNanos = SwerveModule.nanoClock.getAsLong();
        }

        /** 四顆都轉到出發方向了嗎 */
        private boolean wheelsAligned() {
            for (SwerveModulePod pod : pods) {
                if (!pod.module.isTurnStalled()
                        && Math.abs(pod.module.getAngleErrorRad()) > ModuleConstants.kStartAlignedRad) return false;
            }
            return true;
        }

        /** 電池電壓 (V)：kVoltageReadSec 內用上次的值，補償與畫面共用 */
        public double getBatteryVolts() {
            double sinceReadSec = (SwerveModule.nanoClock.getAsLong() - readNanos) / 1e9;
            if (sinceReadSec > DriveConstants.kVoltageReadSec) readVoltage();
            return volts;
        }

        /** 還沒存零點的 pod 代號，例如 "FL BR" */
        public String getUnsavedPods() {
            StringBuilder names = new StringBuilder();
            for (SwerveModulePod pod : pods) {
                if (!pod.module.isOffsetSaved()) names.append(names.length() == 0 ? "" : " ").append(pod.module.getName());
            }
            return names.toString();
        }

        private void readVoltage() {
            volts = battery.getVoltage();
            // ! 讀到太低的值是感測器異常，這時不補償，避免功率爆衝
            scale = volts > 6.0 ? DriveConstants.kNominalVoltageVolts / volts : 1.0;
            readNanos = SwerveModule.nanoClock.getAsLong();
        }
    }

    /**
     * PathForesight：Pedro 的 Foresight，改成「沿著路線」預測車子會停在哪
     * ! 原本把車身前後、左右的速度分開平方，斜走時預測點會歪到路線外；走曲線時又假設車子沿切線直衝。
     * ! 兩種都會讓車子去修正不存在的誤差：斜直線走歪、曲線往內切
     */
    private static final class PathForesight extends Foresight {
        // 6-0 起步（鎖死，不調）
        private static final double kMovingInPerSec = 8.0;     // 換路徑時比這快 = 接著跑
        private static final double kDepartedInPerSec = 2.0;

        // 6-0-1 最後的直線（鎖死，不調）：現在的方向跟終點的方向差 15° 以內
        private static final double kStraightCos = Math.cos(Math.toRadians(15.0));
        private static final double kFullBrakeIn = 20.0;
        // 6-0-2 轉向伺服的延遲（鎖死，不調）
        private static final double kSteerLeadSec = 0.1;       // 輪子提早這麼久轉向前方的方向
        private static final double kCurveSteerLeadSec = 0.05; // 彎道上提早少一點，不然會往內切
        private static final double kSideLeadSec = 0.04;       // 直線上往旁邊修正時提早收手
        // 6-0-3 途中放鬆車頭（鎖死，不調）：.linear 只要求終點的角度，途中輕輕轉，輪子才不會左右抖
        // ! 固定角度、朝切線、看一點、短的急彎都不放鬆：模擬放鬆後會更常衝過終點
        private static final double kRelaxMinLengthIn = 45.0;  // 比這短的路不放鬆
        private static final double kFullHeadingIn = 15.0;
        private static final double kLinearToleranceRad = Math.toRadians(2.0);
        private static final Controller kRelaxedHeading = Controller.proportional(0.5);   // 單位 power/rad
        // 6-0-4 直線行進中的修正上限（鎖死，不調）：3-1 的 P 是停點推得動車用的，行進中照用輪子會左右抖
        private static final double kPathSideP = 0.1;          // 單位 power/in，往旁邊拉回路線
        private static final double kPathSideDeadbandIn = 0.2; // 偏這麼少不修
        private static final double kPathHeadingP = 1.5;       // 單位 power/rad
        private static final double kPathHeadingMaxRad = Math.toRadians(10.0);   // 車頭歪超過這個就用原本的 P
        // ! 車頭轉得比這快也要用原本的 P：不然出發時大轉車頭會煞不住，多轉過頭 5° 以上
        private static final double kPathHeadingMaxRadPerSec = 0.6;

        // 6-0-5 沿路線的速度（鎖死，不調）
        private static final double kPlanDecelTrust = 0.6;     // 規劃的減速度 = 量到的自然減速度 × 這個
        private static final double kPlanLeadTrust = 0.6;      // 量到的煞車延遲，提早幾成
        private static final double kCurveAccelInPerSec2 = DistanceUnit.METER.toInches(2.6);   // 彎道往內的加速度
        private static final double kCornerCutIn = 2.0;        // 不停車的轉角最多切掉多少
        private static final double kEndP = 6.0;               // 單位 1/s，終點前：剩 1 in 就最快 6 in/s
        private static final double kSpeedP = 0.015;           // 單位 power / (in/s)
        private static final double kFullPowerGapInPerSec = 10.0;
        private static final double kTopSpeedInPerSec = DistanceUnit.METER.toInches(AutoConstants.kTopSpeedMps);   // maxPathSpeed 的 1.0
        private static final double kFullSpeedInPerSec = DistanceUnit.METER.toInches(DriveConstants.kMaxAchievableSpeedMps);
        private static final double kMaxPushPower = 0.7;       // 單位 power
        private static final double kMaxBrakePower = 0.3;      // 單位 power
        private static final double kvPower = DistanceUnit.INCH.toMeters(DriveConstants.kDriveKvPowerPerMps);   // 單位 power / (in/s)

        private final ForesightConfig config;
        private final double maxSpeedInPerSec, ksPower, planDecelInPerSec2, planLeadSec;
        private double[][] plan;                // 每一段的速度上限 (in/s)，見 6-4
        private final Controller fullHeading;   // kHeadingP 的車頭修正
        private final Controller pathHeading;   // 直線行進中的車頭修正
        private final double pathSideScale;     // 直線行進中，側向偏離只算幾成，範圍 0 ~ 1
        private boolean relaxHeading;           // true = 這一段途中可以放鬆車頭
        private PathTracker path;    // 正在走的路徑
        private boolean departed;    // false = 還在對輪
        private Curve curve;         // 正在走的那一段
        private Pose pose;           // 這一圈的車子位置 (in / rad)

        private PathForesight(ForesightConfig config, Gains gains) {
            super(config);
            this.config = config;
            maxSpeedInPerSec = gains.maxSpeedInPerSec;
            ksPower = gains.ksPower;
            planDecelInPerSec2 = kPlanDecelTrust * gains.naturalDecelInPerSec2;
            planLeadSec = kPlanLeadTrust * gains.brakeDelaySec;
            fullHeading = config.headingFeedback.get();
            pathHeading = Controller.proportional(Math.min(kPathHeadingP, gains.headingP));
            pathSideScale = kPathSideP / Math.max(kPathSideP, gains.translationP);
        }

        @Override
        public DrivePowers calculatePath(Drivetrain drivetrain, PathTracker path, MotionState state, double dtSec) {
            // 6-1 新的路徑而且車子是停的 → 先對輪再出發
            CompensatedSwerve swerve = (CompensatedSwerve) drivetrain;
            double speedInPerSec = state.velocity().linSpeed();
            if (path != this.path) {
                this.path = path;
                planSpeeds(path.path().getSegments());
                departed = speedInPerSec > kMovingInPerSec;
                swerve.setAligning(!departed);
            }
            departed |= !swerve.aligning && speedInPerSec > kDepartedInPerSec;
            // ! 還沒出發時平移速度要當成 0：Pedro 看到「往反方向」的速度會把那個方向的功率壓到 0.2，
            // ! 停著時速度的雜訊忽正忽負，斜著出發時目標輪向就會在 16°、45°、74° 之間亂跳
            // ! 旋轉速度要留著：出發時先大轉車頭的話，Pedro 要靠它提早煞住，不然 90° 會轉過頭 30° 以上
            if (!departed) state = MotionState.ofVelocity(state.pose(), new Velocity(0.0, 0.0, state.velocity().omega));

            if (curve != path.current().curve) relaxHeading = onlyEndHeadingMatters(path.current());
            curve = path.current().curve;
            pose = state.pose();
            if (relaxHeading && remainingDistance() > kFullHeadingIn) {
                config.headingFeedback.set(kRelaxedHeading);
            } else if (curve != null && closestTangent() != null && isLastStraight()
                    && Math.abs(SwerveMath.angleWrapRad(path.current().heading(1.0) - pose.heading())) < kPathHeadingMaxRad
                    && Math.abs(state.twist().omega) < kPathHeadingMaxRadPerSec) {
                config.headingFeedback.set(pathHeading);
            }
            DrivePowers powers = super.calculatePath(drivetrain, path, state, dtSec);
            config.headingFeedback.set(fullHeading);   // ! 設定是共用的，守住定點也用它，一定要換回來
            if (curve != null) swerve.velocity = velocityAlongPath(state);
            return powers;
        }

        @Override
        public DrivePowers calculateHold(Drivetrain drivetrain, Pose target, MotionState state,
                                         boolean useScaling, double dtSec) {
            curve = null;
            CompensatedSwerve swerve = (CompensatedSwerve) drivetrain;
            swerve.setAligning(false);   // 還沒出發就改成守住定點
            swerve.velocity = state.twist();
            return super.calculateHold(drivetrain, target, state, useScaling, dtSec);
        }

        // 6-4 沿路線的速度規劃：彎道、終點前先慢下來，減速由馬達做，不靠輪子轉到側面刮地
        // ! Foresight 原本只看「離終點多遠」，彎道照樣全速，而且前後、左右各自限制煞車功率（mecanum 的想法）

        /** 每一段每隔約 1 in 最快可以多快：先看彎度，再從終點往回推煞得住的速度 */
        private void planSpeeds(List<PathSegment> segments) {
            plan = new double[segments.size()][];
            double exit = 0.0;                             // 單位 in/s，這一段走完時可以多快
            for (int i = plan.length - 1; i >= 0; i--) {
                Curve shape = segments.get(i).curve;
                if (i < plan.length - 1) exit = Math.min(plan[i + 1][0], cornerSpeed(shape.tangent(1.0), segments.get(i + 1).curve.tangent(0.0)));
                int count = Math.max(2, (int) Math.ceil(shape.length()));
                double stepIn = shape.length() / count;
                plan[i] = new double[count + 1];
                plan[i][count] = exit;
                for (int k = count - 1; k >= 0; k--) {
                    double bend = Math.abs(shape.curvature(shape.parameter((double) k / count)));
                    double curveLimit = bend > 1e-4 ? Math.sqrt(kCurveAccelInPerSec2 / bend) : Double.POSITIVE_INFINITY;
                    plan[i][k] = Math.min(curveLimit, Math.sqrt(plan[i][k + 1] * plan[i][k + 1] + 2.0 * planDecelInPerSec2 * stepIn));
                }
            }
        }

        /** 不停車的轉角可以多快：當成切掉 kCornerCutIn 的圓弧 */
        private static double cornerSpeed(Vector2D from, Vector2D to) {
            double half = Math.cos(Math.acos(SwerveMath.clamp(from.dot(to), -1.0, 1.0)) / 2.0);
            if (half > 0.9999) return Double.POSITIVE_INFINITY;
            return Math.sqrt(kCurveAccelInPerSec2 * kCornerCutIn * half / (1.0 - half));
        }

        /** 沿路線的功率：負的 = 馬達出力煞車 */
        @Override
        public double drive(boolean isBraking, double profiledTargetVelocity, double deltaTime, double angleToTangent,
                            double tangentialVel, MotionState state, Curve curve, Drivetrain drivetrain) {
            double[] speeds = plan[path.currentIndex()];
            double length = curve.length(), stepIn = length / (speeds.length - 1);
            double aheadIn = Math.max(0.0, tangentialVel) * planLeadSec;
            double at = SwerveMath.clamp((length - remainingDistance() + aheadIn) / stepIn, 0.0, speeds.length - 1.001);
            int k = (int) at;
            double limit = speeds[k] + (speeds[k + 1] - speeds[k]) * (at - k);
            double top = kTopSpeedInPerSec * config.maxPathSpeed.get();   // 沒有限速 = 無限大
            boolean slowing = limit < top && speeds[k + 1] < speeds[k];
            double target = Math.min(top, limit);
            if (path.remainingPaths() == 1) target = Math.min(target, kEndP * remainingDistance());
            double pushLimit = Math.min(1.0, kMaxPushPower + kvPower * Math.max(0.0, tangentialVel));
            if (target >= maxSpeedInPerSec && target > tangentialVel + kFullPowerGapInPerSec) return pushLimit;   // 還差很多：全功率加速
            target = Math.min(target, kFullSpeedInPerSec);
            // ! 快到終點時減速量要跟著變小：不然功率變成負的，會停在終點前 1 in
            double accel = slowing ? Math.max(-kEndP * target, (speeds[k + 1] * speeds[k + 1] - speeds[k] * speeds[k]) / (2.0 * stepIn)) : 0.0;
            double power = ksPower + kvPower * (target + OIConstants.kDriveLagSec * accel) + kSpeedP * (target - tangentialVel);
            // * 起步不要一次給滿：電流跟「功率 − 車速用掉的」成正比，電壓才不會掉太多
            return SwerveMath.clamp(power, config.brakeAtEnd.get() ? -kMaxBrakePower : 0.0, pushLimit);
        }

        /**
         * 沿路線的車速（車身座標），給輪向用
         * ! 不用實際車速的方向：輪子會跟著車子一起偏
         */
        private Twist velocityAlongPath(MotionState state) {
            double speed = Math.max(0.0, state.velocity().toVector2D().dot(closestTangent()));
            double length = curve.length();
            double aheadIn = SwerveMath.clamp(length - remainingDistance() + speed * (isLastStraight() ? kSteerLeadSec : kCurveSteerLeadSec), 0.0, length);
            Vector2D velocity = curve.tangent(curve.parameter(aheadIn / length)).times(speed)
                    .rotate(-state.pose().heading());
            return new Twist(velocity.x(), velocity.y(), state.twist().omega);
        }

        /** true = 夠長的 .linear，而且頭尾角度不同：車頭照走過的比例平均轉 */
        private static boolean onlyEndHeadingMatters(PathSegment segment) {
            double startRad = segment.heading(0.0);
            double turnRad = SwerveMath.angleWrapRad(segment.heading(1.0) - startRad);
            if (segment.curve.length() < kRelaxMinLengthIn || Math.abs(turnRad) < kLinearToleranceRad) return false;
            for (double done = 0.25; done < 1.0; done += 0.25) {
                double turnedRad = segment.heading(segment.curve.parameter(done)) - startRad;
                if (Math.abs(SwerveMath.angleWrapRad(turnedRad - done * turnRad)) > kLinearToleranceRad) return false;
            }
            return true;
        }

        /** true = 到這一段終點為止幾乎是直的 */
        private boolean isLastStraight() {
            return closestTangent().dot(curve.tangent(1.0)) > kStraightCos;
        }

        /** 主動煞車會走多遠（場地座標的位移，in / rad） */
        @Override
        public Pose getBrakeDisplacement(Twist twist, double headingRad) {
            if (curve == null) return super.getBrakeDisplacement(twist, headingRad);
            double full = isLastStraight() || remainingDistance() < kFullBrakeIn ? 1.0 / kBrakeTrust : 1.0;
            return alongPath(twist, headingRad, full * config.linearBrakeCoefficients.get().get(0, 0),
                    full * config.quadraticBrakeCoefficients.get().get(0, 0));
        }

        /** 距離 = linear·v + quadratic·v·|v|，沿路線與垂直路線各算一次 */
        private Pose alongPath(Twist twist, double headingRad, double linear, double quadratic) {
            // 6-5 速度與目前偏離，拆成沿路線、垂直路線
            Vector2D tangent = closestTangent(), normal = closestNormal();
            Vector2D velocity = twist.toVector2D().toWorldFrame(headingRad);
            double along = velocity.dot(tangent), across = velocity.dot(normal);
            Vector2D offset = pose.toVector2D().minus(closestPose().toVector2D());

            // 6-6 預測點在路線的哪裡
            double length = curve.length();
            double atIn = length - remainingDistance() + offset.dot(tangent) + along * (linear + quadratic * Math.abs(along));
            double onCurveIn = SwerveMath.clamp(atIn, 0.0, length);
            double t = curve.parameter(onCurveIn / length);
            // ! 急彎不加 kSideLeadSec：模擬會離線更遠
            double sideLeadSec = isLastStraight() ? kSideLeadSec : 0.0;
            double sideIn = offset.dot(normal) + across * (sideLeadSec + linear + quadratic * Math.abs(across));
            if (isLastStraight()) {
                sideIn = pathSideScale * Math.signum(sideIn) * Math.max(0.0, Math.abs(sideIn) - kPathSideDeadbandIn);
            }
            Vector2D predicted = curve.get(t).plus(curve.tangent(t).times(atIn - onCurveIn))
                    .plus(curve.leftNormal(t).times(sideIn));

            // 6-7 旋轉照 Pedro 原本的算法
            Vector2D moved = predicted.minus(pose.toVector2D());
            Vector2D turnBrake = config.headingBrakeCoefficients.get();
            return new Pose(moved.x(), moved.y(),
                    twist.omega * (turnBrake.x() + turnBrake.y() * Math.abs(twist.omega)));
        }
    }
}
