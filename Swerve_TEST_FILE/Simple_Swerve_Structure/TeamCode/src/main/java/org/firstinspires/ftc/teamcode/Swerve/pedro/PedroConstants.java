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
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;

import java.util.Map;

/**
 * Pedro Pathing 設定：Follower = 定位（Pinpoint）+ 底盤（Swerve）+ 演算法（Foresight）
 *
 * 要調的數字只有 3-1 那幾個，用調參網頁「Pedro」那一章量；3-1-1 的選項由網頁「路線選項」自動比較
 *
 * 單位：Pedro 一律用 in / rad，跟 Constants 的公尺不同
 * ! 自動 OpMode 裡不要再建 SwerveSubsystem：它會搶 Pinpoint，還會改掉目前的位置
 *
 * 檔案分區：
 *   1. 定位：Pinpoint
 *   2. 底盤：Swerve
 *   3. 演算法：Foresight
 *   4. 工廠方法
 *   5. 工具方法
 *   6. 內部類別：SafePinpoint（壞讀保護）、SwerveModulePod（把輪子交給 Pedro）、
 *      CompensatedSwerve（電壓補償、各方向一樣的減速度）、PathForesight（沿著路線預測煞車位置）
 */
public class PedroConstants {

    // =====================================================================
    // 1. 定位：Pinpoint
    // =====================================================================

    // 輪型、offset、方向都讀 Constants 的 GyroConstants（跟 SwerveSubsystem 共用）
    // * 用調參網頁「里程計裝在哪裡」量，結果填在 GyroConstants 3-2，不要填在這裡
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

    // 3-1 要調的數字：現在是起始值，照調參網頁「Pedro」那一章量完後替換
    public static final double kMaxSpeedInPerSec = 65.0;        // TODO: 全速能跑多快，單位 in/s（網頁「Pedro」會量）
    public static final double kNaturalDecelInPerSec2 = 60.0;   // TODO: 放掉油門後慢下來的減速度，單位 in/s²（網頁「Pedro」會量）
    public static final double kTranslationP = 0.2;             // TODO: 偏 1 in 用多少功率拉回來，單位 power/in（測試「停住不動」試）
    public static final double kHeadingP = 3.0;                 // TODO: 歪 1 rad 用多少功率轉回來，單位 power/rad（測試「停住不動」試）

    // 3-1-1 Foresight 選項（Pedro 官方的 Foresight Options）：下面都是官方預設值
    // * 不用自己試：網頁「路線選項」會一個一個換、量時間，明顯比較好才建議改
    public static final double kHeadingDriveRatio = 0.5;                  // 轉車頭與前進誰優先，範圍 0 ~ 1，越大越先轉車頭
    public static final boolean kBrakeAtEnd = true;                       // true = 到終點前主動煞車；false = 只靠滑行
    public static final double kTranslationalDeviationToleranceIn = 2.5;  // 單位 in：偏離超過這個就先修位置
    public static final double kHeadingDeviationToleranceDeg = 11.25;     // 單位 deg，範圍 0 ~ 180：歪超過這個就先修車頭
    public static final boolean kCosineScale = false;                     // true = 偏離超過容許值 2 倍時，先停止前進、只做修正

    // 3-2 走路徑時的功率 = kS + kV × 速度（鎖死，不調）
    // * kS 用 DriveConstants 量到的值；還沒量（0）或比 0.05 小，就用 0.05
    // * kV 故意比實際需要的（約 0.012）大，終點前功率才夠推動車子，不會停在半路
    private static final double kMinCoastKs = 0.05;                                        // 單位 power
    private static final double kCoastKv = 0.020;                                          // 單位 power / (in/s)

    // 3-3 交給 Pedro
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // 3-3-1 偏離路線、歪頭時的修正力道
        // * 由 4 的 createAlgorithm() 設定：調參網頁可以即時換數字，自動 OpMode 一定用上面的常數

        // 3-3-2 前進功率（也在 createAlgorithm() 設定）；brake 只有快衝過頭時才用（鎖死，不調）
        c.brake.set(Controller.proportionalFeedforward(0.017));

        // 3-3-3 車子的能力（swerve 前後左右一樣快）
        c.maxAchievableForwardVelocity.set(kMaxSpeedInPerSec);
        c.maxAchievableStrafeVelocity.set(kMaxSpeedInPerSec);
        c.naturalForwardDeceleration.set(kNaturalDecelInPerSec2);
        c.naturalStrafeDeceleration.set(kNaturalDecelInPerSec2);

        // 3-3-4 預估「現在放掉油門會停在哪」：距離 = 0.01·v + 0.6 × v² / (2·減速度)
        // * 只取理論距離的 6 成：模擬比過 6、8、10 成，6 成走曲線最貼路線（鎖死，不調）
        // * 這個距離怎麼換成場地上的位置，見 6 的 PathForesight
        // ! linearBrake 不能填 0：剛好停在終點上時 Pedro 會算出 NaN 功率
        double quadratic = 0.3 / kNaturalDecelInPerSec2;
        c.linearBrakeCoefficients.set(Matrix.diag(0.01, 0.01));
        c.quadraticBrakeCoefficients.set(Matrix.diag(quadratic, quadratic));
        // * 旋轉的這兩個值要比「放掉油門自由轉」小：車子到點前會主動煞住旋轉（鎖死，不調）
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05, 0.03));   // 單位 s、s²/rad

        // 3-3-5 煞車最多用到自然減速度（鎖死，不調）：swerve 反轉馬達急煞會左右搖晃
        // ! 不要設定 maxAccelerationConstraint：3.0.2 版設了車子不會動
        c.maxDecelerationScale.set(1.0);

        // 3-3-6 怎樣算到點（鎖死，不調）：三個誤差都夠小，或在終點附近超過 0.3 s
        c.translationalConstraint.set(0.5);              // 單位 in
        c.headingConstraint.set(Math.toRadians(2.0));    // 單位 rad
        c.velocityConstraint.set(2.0);                   // 單位 in/s
        c.timeoutConstraint.set(300.0);                  // 單位 ms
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
        return createAlgorithm(kTranslationP, kHeadingP, DriveConstants.kDriveKsPower);
    }

    /** 演算法：指定修正力道與 kS（調參網頁用，數字的意思見 3-1、3-2） */
    public static Algorithm createAlgorithm(double translationP, double headingP, double ksPower) {
        // ! 設定是 static，上一個 OpMode 改過的值會留著，所以每次都要重新設定
        foresightConfig.forwardTranslational.set(Controller.proportional(translationP));
        foresightConfig.strafeTranslational.set(Controller.proportional(translationP));
        foresightConfig.headingFeedback.set(Controller.proportional(headingP));
        foresightConfig.coast.set(Controller.staticTargetFeedforward(Math.max(kMinCoastKs, ksPower))
                .plus(Controller.proportionalFeedforward(kCoastKv)));
        // * 上一次 OpMode 在限速路徑中途被停掉時，限速會留在 static 設定裡，所以每次先清掉
        foresightConfig.maxPathSpeed.set(ForesightConfig.Constraint.NONE);
        // * 3-1-1 的選項：調參網頁比較時會暫時換掉，所以每次也要設回來
        foresightConfig.headingDriveRatio.set(kHeadingDriveRatio);
        foresightConfig.brakeAtEnd.set(kBrakeAtEnd);
        foresightConfig.translationalDeviationTolerance.set(kTranslationalDeviationToleranceIn);
        foresightConfig.headingDeviationTolerance.set(Math.toRadians(kHeadingDeviationToleranceDeg));
        foresightConfig.cosineScale.set(kCosineScale);
        return new PathForesight(foresightConfig);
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

    /**
     * 把一顆模組包成 Pedro 的 pod
     *
     * @param index 第幾顆：0 FL、1 FR、2 BL、3 BR
     */
    private static SwerveModulePod pod(SwerveModule module, int index) {
        double forwardIn = DistanceUnit.METER.toInches(DriveConstants.kWheelXMeters[index]);
        double leftIn = DistanceUnit.METER.toInches(DriveConstants.kWheelYMeters[index]);
        // ! Pedro 的 pod 位置 y 是往「右」為正，所以取負號（說明見 SwerveModulePod）
        return new SwerveModulePod(module, Vector2D.cartesian(forwardIn, -leftIn));
    }

    // =====================================================================
    // 6. 內部類別
    // =====================================================================

    /**
     * SafePinpoint：Pinpoint 壞讀保護
     * ! I2C 讀失敗時 Pinpoint 會回報位置 (0, 0, 0)，直接用的話 Pedro 會以為車子瞬間跳回原點而亂衝
     * 做法：狀態不對就沿用上一筆；連續讀不到 kPoseLostSec 以上 isLost() = true，由 OpMode 停車
     * * GyroConstants 的 kUseControlHubImu = true 時，朝向換成 Control Hub 的 IMU（位置、速度不變）
     * ! 斷線過就不會自己恢復：Pinpoint 斷電後位置、offset、方向設定都會消失，接好線也要重新按 INIT
     */
    public static final class SafePinpoint implements Localizer {
        private final GoBildaPinpointDriver pinpoint;
        private final PinpointLocalizer inner;
        private final SwerveSubsystem.HubHeading hubHeading;   // null = 沒有選用 Control Hub 的 IMU
        private MotionState lastGood;    // 上一筆正常的位置與速度
        private long lastGoodNanos;      // 單位 ns
        private boolean lastReadOk;      // true = 上一圈正常
        private boolean everReady;       // true = 曾經正常過（開機校正 IMU 的那段時間不算斷線）
        private boolean lost;            // true = 斷線過，要重新按 INIT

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
            // * 從第一次讀壞開始計時：動作花了很久、剛好接著讀壞一圈，不算斷線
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
     *
     * 分工：
     *   - Pedro 的 Swerve：算每顆輪子的「方向 + 功率」，並乘上四輪平均 |cos(角度誤差)|（輪子沒對準時自動降速）
     *   - 這個類別：換算角度慣例
     *   - SwerveModule：選比較近的那一邊（轉 180° + 馬達反轉）、轉向控制、寫硬體
     *
     * 角度慣例（都是 rad、逆時針為正，只差 90°）：
     *   Pedro 0 = 朝右、π/2 = 朝前；SwerveModule 0 = 朝前 → 模組角度 = Pedro 角度 − π/2
     *
     * 位置慣例（in）：x = 往前，y = 往「右」
     * ! 官方範例寫 y 往左為正，跟 3.0.2 的程式相反；照抄的話純旋轉時四輪會朝外、車子不會轉
     */
    private static final class SwerveModulePod implements SwervePod {

        // 6-1 小功率保持輪向（鎖死，不調）
        // * 停在終點時修正功率很小，方向卻一直小幅跳動；差不多同方向就不重新轉，輪子才不會原地抖
        private static final double kLowPower = 0.15;                                      // 單位 power，範圍 0 ~ 1
        private static final double kSameDirectionCos = Math.cos(Math.toRadians(35.0));    // 相差 35° 以內算同方向

        // 6-2 模組與狀態
        private final SwerveModule module;
        private final Vector2D offset;       // 模組相對車子中心的位置 (in)
        private double targetRad;            // 單位 rad：目前的目標輪向（SwerveModule 慣例）
        private DcMotor.ZeroPowerBehavior zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT;

        /**
         * @param module 自己的 Swerve 模組
         * @param offset 模組相對車子中心的位置 (in)，x 往前、y 往右
         */
        public SwerveModulePod(SwerveModule module, Vector2D offset) {
            this.module = module;
            this.offset = offset;
            targetRad = module.getAngleRad();
        }

        /** 目前輪向（Pedro 慣例，rad）；Pedro 每圈每顆呼叫一次，順便讀編碼器 */
        @Override
        public double getAngle() {
            module.update();
            return SwerveMath.angleWrapRad(module.getAngleRad() + Math.PI / 2.0);
        }

        /**
         * @param targetAngleRad     目標輪向（Pedro 慣例，rad）
         * @param drivePower         驅動功率（已乘平均 |cos|，範圍 0 ~ 1）
         * @param ignoreAngleChanges true = 停車，輪子保持目前方向
         */
        @Override
        public void move(double targetAngleRad, double drivePower, boolean ignoreAngleChanges) {
            module.setZeroPowerBehavior(zeroPowerBehavior);

            // 6-3 Pedro 算出 NaN 時當成停車
            // ! NaN 傳進轉向控制器後會一直留著，那顆輪子就再也不會轉
            if (Double.isNaN(targetAngleRad) || Double.isNaN(drivePower)) {
                module.setDesiredPower(targetRad, 0.0, true);
                return;
            }

            // 6-4 停車，或功率小而且差不多同方向 → 不換輪向，功率只取沿目前輪向的分量
            double newTargetRad = SwerveMath.angleWrapRad(targetAngleRad - Math.PI / 2.0);
            double along = Math.cos(newTargetRad - targetRad);
            if (ignoreAngleChanges || (drivePower < kLowPower && Math.abs(along) > kSameDirectionCos)) {
                drivePower *= along;
            } else {
                targetRad = newTargetRad;
            }
            module.setDesiredPower(targetRad, drivePower, ignoreAngleChanges);
        }

        // * 放鬆 / 煞車先記著，move() 才寫硬體：Pedro 停車時同一圈會先設煞車再設放鬆，直接寫會多兩次通訊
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

    /**
     * CompensatedSwerve：Pedro 的 Swerve 加上兩件事
     *   - 電壓補償：電池越低，功率自動加大，讓車速不隨電壓變
     *   - 往哪個方向走，自然減速度都一樣
     */
    public static final class CompensatedSwerve extends Swerve {
        private final VoltageSensor battery;
        private double volts;            // 單位 V：最近一次讀到的電壓
        private double scale;            // 標稱電壓 / 目前電壓
        private long readNanos;          // 單位 ns：上次讀電壓的時間

        private final SwerveModulePod[] pods;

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
            super.applyDrive(new DrivePowers(
                    powers.forward() * limited, powers.strafe() * limited, powers.turn() * limited));
        }

        /**
         * 往 thetaRad 方向走時的自然減速度 (in/s²)
         * ! Pedro 預設的公式是給 mecanum 用的：前後、左右一樣時，斜走 45° 會多算 41%，太晚開始減速
         * * swerve 的輪子會轉到行進方向，所以跟速度一樣用橢圓（前後 = 左右時就是圓）
         */
        @Override
        public double interpolateAcceleration(double forward, double strafe, double thetaRad) {
            return interpolateVelocity(forward, strafe, thetaRad);
        }

        /**
         * 電池電壓 (V)：kVoltageReadSec 內用上次的值，補償與畫面共用
         * * 讀電壓要單獨佔一次通訊，所以不每圈讀
         */
        public double getBatteryVolts() {
            double sinceReadSec = (SwerveModule.nanoClock.getAsLong() - readNanos) / 1e9;
            if (sinceReadSec > DriveConstants.kVoltageReadSec) readVoltage();
            return volts;
        }

        /** 還沒存零點的 pod 代號，例如 "FL BR"；都存過就是空字串（INIT 畫面用） */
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
     *
     * ! 原本把車身前後、左右的速度分開平方，斜走時預測點會歪到路線外；走曲線時又假設車子沿切線直衝。
     * ! 兩種都會讓車子去修正不存在的誤差：斜直線走歪、曲線往內切
     * 做法：沿路線會再滑多遠，就在路線上往前量多遠；垂直路線的方向另外算
     * * 前後、左右的煞車係數要填一樣（swerve 本來就一樣），這裡只讀前後那一個
     */
    private static final class PathForesight extends Foresight {
        private final ForesightConfig config;
        private Curve curve;         // 正在走的那一段；null = 守住定點
        private Pose pose;           // 這一圈的車子位置 (in / rad)

        private PathForesight(ForesightConfig config) {
            super(config);
            this.config = config;
        }

        @Override
        public DrivePowers calculatePath(Drivetrain drivetrain, PathTracker path, MotionState state, double dtSec) {
            // * 換到下一段時 Pedro 會再呼叫一次這個方法，所以 curve 一定是目前這一段
            curve = path.current().curve;
            pose = state.pose();
            return super.calculatePath(drivetrain, path, state, dtSec);
        }

        @Override
        public DrivePowers calculateHold(Drivetrain drivetrain, Pose target, MotionState state,
                                         boolean useScaling, double dtSec) {
            curve = null;
            return super.calculateHold(drivetrain, target, state, useScaling, dtSec);
        }

        /** 主動煞車會走多遠（場地座標的位移，in / rad） */
        @Override
        public Pose getBrakeDisplacement(Twist twist, double headingRad) {
            if (curve == null) return super.getBrakeDisplacement(twist, headingRad);
            return alongPath(twist, headingRad, config.linearBrakeCoefficients.get().get(0, 0),
                    config.quadraticBrakeCoefficients.get().get(0, 0));
        }

        /** 放掉油門會滑多遠（場地座標的位移，in / rad）：v² / (2·減速度) */
        @Override
        public Pose getCoastDisplacement(Twist twist, double headingRad) {
            if (curve == null) return super.getCoastDisplacement(twist, headingRad);
            return alongPath(twist, headingRad, 0.0, 0.5 / config.naturalForwardDeceleration.get());
        }

        /** 剩這麼多距離時最快可以多快；每個方向都當成往正前方走 */
        @Override
        public double getVelocityToBrakeInTime(double remainingIn, Vector2D tangent, double headingRad) {
            return super.getVelocityToBrakeInTime(remainingIn, Vector2D.cartesian(1.0, 0.0), 0.0);
        }

        /** 距離 = linear·v + quadratic·v·|v|，沿路線與垂直路線各算一次 */
        private Pose alongPath(Twist twist, double headingRad, double linear, double quadratic) {
            // 6-5 速度與目前偏離，拆成沿路線、垂直路線
            Vector2D tangent = closestTangent(), normal = closestNormal();
            Vector2D velocity = twist.toVector2D().toWorldFrame(headingRad);
            double along = velocity.dot(tangent), across = velocity.dot(normal);
            Vector2D offset = pose.toVector2D().minus(closestPose().toVector2D());

            // 6-6 預測點在路線的哪裡；超出頭尾時沿著端點的方向直直延伸
            double length = curve.length();
            double atIn = length - remainingDistance() + offset.dot(tangent) + along * (linear + quadratic * Math.abs(along));
            double onCurveIn = SwerveMath.clamp(atIn, 0.0, length);
            double t = curve.parameter(onCurveIn / length);
            double sideIn = offset.dot(normal) + across * (linear + quadratic * Math.abs(across));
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
