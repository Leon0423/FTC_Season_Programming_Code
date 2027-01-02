package desktopsim;

import android.content.Context;
import android.content.SharedPreferences;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PodConfig;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;

/** 假硬體：把 RobotPhysics 接到「真正的」SwerveModule / SwerveSubsystem */
public final class SimHardware extends HardwareMap {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    public final RobotPhysics physics;

    // 1-1 雜訊與延遲（假設值）
    public double encoderNoiseDeg = 0.4;       // 轉向編碼器雜訊（標準差）
    public double velNoiseMps = 0.01;
    public double writeDelaySec = 0.004;
    public double pinpointLagSec = 0.004;

    // 1-2 故障注入
    public final boolean[] driveWiredBackwards = new boolean[4];   // 驅動馬達方向接反
    public final boolean[] servoWiredBackwards = new boolean[4];   // 轉向伺服方向接反
    public final boolean[] turnMountedBackwards = new boolean[4];
    public final double[] offsetErrorDeg = new double[4];          // 零點歪掉（單位 deg）
    public final boolean[] encoderDead = new boolean[4];           // 轉向編碼器斷線：電壓停在原地
    public double encoderSeamDeg = 0.0;
    public final int[] wiredTo = {0, 1, 2, 3};
    public boolean pinpointDead = false;       // true = I2C 讀取失敗（新韌體：全部回傳 0）
    public boolean pinpointRebooted = false;   // true = 斷電後剛接回來：位置與朝向從 0 重新算
    public boolean podsUnplugged = false;      // true = 兩條里程輪線都掉了：位置不會動
    public boolean hubImuDead = false;         // true = Control Hub IMU 讀取失敗
    public boolean xPodReversed = false;
    public boolean yPodReversed = false;
    public double trueXPodOffsetMm = GyroConstants.kPinpointXPodOffsetMm;
    public double trueYPodOffsetMm = GyroConstants.kPinpointYPodOffsetMm;

    public double turretMountErrorDeg = 0.0;
    public boolean turretEncoderDead = false;  // true = 砲台編碼器斷線，讀到 0 V

    public Runnable onPinpointRead = () -> { };

    public boolean secondWheelStuck = false;   // true = B 的飛輪不會轉
    public final RobotPhysics second = new RobotPhysics();   // 雙砲台的 B：只用裡面的飛輪與砲台
    private boolean secondUsed = false;        // 程式沒用到 B 就不算，省時間

    // 1-3 統計
    public int hubWrites = 0;                  // 馬達 + 伺服寫入次數
    public int voltageReads = 0;

    // 1-4 內部
    private final Random random;
    private final Map<String, Object> devices = new HashMap<>();
    private final double[] commandedDrive = new double[4];   // 程式寫下的功率（還沒生效）
    private final double[] commandedTurn = new double[4];
    private final boolean[] commandedBrake = {true, true, true, true};
    private final boolean[] driveReversed = new boolean[4];
    private final boolean[] servoReversed = new boolean[4];
    private final double[] lastVolts = new double[4];
    private final SimPinpoint pinpoint = new SimPinpoint();
    private double hubImuOffsetRad = Math.toRadians(100.0);
    private double sensedX, sensedY, sensedHeading, sensedVx, sensedVy, sensedOmega;
    private double lastX, lastY, lastHeading;
    private double xPodOffsetMm = trueXPodOffsetMm;
    private double yPodOffsetMm = trueYPodOffsetMm;
    private boolean xPodFlipped = false, yPodFlipped = false;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    public SimHardware(RobotPhysics physics, long seed) {
        this(physics, seed, TurretConstants.kTurrets[0]);
        Turret.forgetTurns();   // 新的一台車，砲台在正前方
    }

    /** turret = 第一座砲台；第二座見 2-5 */
    public SimHardware(RobotPhysics physics, long seed, TurretConfig turret) {
        super(new SimContext(), null);
        this.physics = physics;
        random = new Random(seed);

        // 2-1 控制程式的時鐘換成模擬時間
        SwerveModule.nanoClock = () -> (long) (physics.tSec * 1e9) + 1_000_000_000L;

        // 2-2 四顆 pod
        for (int i = 0; i < 4; i++) {
            final int pod = i;
            PodConfig config = DriveConstants.kAllPods[i];
            devices.put(config.driveMotorName, proxy(DcMotor.class, (o, m, a) -> driveCall(pod, m, a)));
            devices.put(config.turnServoName, proxy(CRServo.class, (o, m, a) -> servoCall(pod, m, a)));
            devices.put(config.turnEncoderName, new AnalogInput(
                    proxy(AnalogInputController.class, (o, m, a) ->
                            m.getName().equals("getAnalogInputVoltage") ? encoderVolts(pod) : defaultValue(m)), pod));
        }

        // 2-3 電壓、Pinpoint、Control Hub IMU
        voltageSensor.put("battery", proxy(VoltageSensor.class, (o, m, a) -> {
            if (!m.getName().equals("getVoltage")) return defaultValue(m);
            voltageReads++;
            return physics.batteryVolts;
        }));
        devices.put(GyroConstants.kPinpointName, pinpoint);
        devices.put(GyroConstants.kControlHubImuName, proxy(IMU.class, (o, m, a) -> {
            if (m.getName().equals("initialize")) return !hubImuDead;
            if (!m.getName().equals("getRobotYawPitchRollAngles")) return defaultValue(m);
            return hubImuDead ? new YawPitchRollAngles(AngleUnit.RADIANS, 0, 0, 0, 0)
                    : new YawPitchRollAngles(AngleUnit.RADIANS,
                            SwerveMath.angleWrapRad(sensedHeading + hubImuOffsetRad), 0, 0, 1);
        }));

        // 2-4 飛輪、送球、砲台
        physics.flywheelTicksPerRev = FlywheelConstants.kTicksPerRev;
        devices.put(SubsystemConstants.kShooters.get(0).flywheelMotorName, proxy(DcMotorEx.class, (o, m, a) -> flywheelCall(physics, m, a)));
        devices.put(IntakeConstants.kRollerName, proxy(DcMotorEx.class, (o, m, a) -> defaultValue(m)));
        devices.put(IntakeConstants.kFeederName, proxy(DcMotorEx.class, (o, m, a) -> {
            if (m.getName().equals("setPower")) physics.feeding = (Double) a[0] * Intake.Mode.SHOOT.feederPower > 0.0;
            return defaultValue(m);
        }));
        addTurret(turret, physics, () -> { });

        // 2-5 雙砲台的第二座
        second.flywheelTicksPerRev = FlywheelConstants.kTicksPerRev;
        if (TurretConstants.kTurrets.length < 2) return;
        devices.put(SubsystemConstants.kShooters.get(1).flywheelMotorName, proxy(DcMotorEx.class, (o, m, a) -> {
            secondUsed = true;
            return secondWheelStuck && m.getName().equals("getVelocity") ? 0.0 : flywheelCall(second, m, a);
        }));
        TurretConfig back = TurretConstants.kTurrets[1];
        if (!back.servoName.equals(turret.servoName)) addTurret(back, second, () -> secondUsed = true);
    }

    /** 一座砲台的伺服（CR 型還有編碼器）；onUse = 程式第一次讓它轉時 */
    private void addTurret(TurretConfig config, RobotPhysics body, Runnable onUse) {
        if (config.type == TurretConstants.Type.SERVO) {
            devices.put(config.servoName, proxy(Servo.class, (o, m, a) -> {
                if (m.getName().equals("setPosition")) {
                    double servoDeg = ((Double) a[0] - config.centerPosition) * TurretConstants.kServoRangeDeg;
                    body.turretServoRad = Math.toRadians(servoDeg / TurretConstants.kGearRatio * config.direction);
                    onUse.run();
                }
                return defaultValue(m);
            }));
            return;
        }
        devices.put(config.servoName, proxy(CRServo.class, (o, m, a) -> {
            if (m.getName().equals("setPower")) {
                body.turretPower = (Double) a[0] * config.direction;
                if (body.turretPower != 0.0) onUse.run();
            }
            return defaultValue(m);
        }));
        devices.put(config.encoderName, new AnalogInput(proxy(AnalogInputController.class, (o, m, a) ->
                m.getName().equals("getAnalogInputVoltage") ? turretVolts(config, body) : defaultValue(m)), 0));
    }

    // =====================================================================
    // 3. 推進時間
    // =====================================================================

    /** 控制程式跑完一圈後呼叫：舊功率 → 新功率生效 → Pinpoint 取樣 → 到下一圈開始 */
    public void advance(double loopSec) {
        double delay = Math.min(writeDelaySec, loopSec * 0.4);
        double lag = Math.min(pinpointLagSec, loopSec * 0.4);
        physics.step(delay);
        for (int i = 0; i < 4; i++) {
            int wheel = wiredTo[i];
            PodConfig config = DriveConstants.kAllPods[wheel];
            boolean driveFlip = driveReversed[i] != (config.driveMotorReversed != driveWiredBackwards[wheel]);
            boolean servoFlip = servoReversed[i] != (config.turnServoReversed != servoWiredBackwards[wheel] != turnMountedBackwards[wheel]);
            physics.drivePower[wheel] = driveFlip ? -commandedDrive[i] : commandedDrive[i];
            physics.turnPower[wheel] = servoFlip ? -commandedTurn[i] : commandedTurn[i];
            physics.driveBrake[wheel] = commandedBrake[i];
        }
        physics.step(loopSec - delay - lag);
        samplePinpoint();
        physics.step(lag);
        if (secondUsed) {
            second.feeding = physics.feeding;
            physics.extraAmps = second.stepMechanismsOnly(loopSec, physics.batteryVolts);
        }
    }

    /** 車子被直接搬到新位置後呼叫：里程輪沒有滾，位置從這裡接續 */
    public void resync() {
        sensedX = lastX = physics.x;
        sensedY = lastY = physics.y;
        sensedHeading = lastHeading = physics.headingRad;
        sensedVx = sensedVy = sensedOmega = 0.0;
    }

    /** 把車子搬到別的地方（m / rad），但感測器回報的位置與朝向不變，就像 INIT 之後才把車子擺好 */
    public void moveTo(double x, double y, double headingRad) {
        hubImuOffsetRad += sensedHeading - headingRad;
        physics.place(x, y, headingRad);
        physics.fieldMeters = DistanceUnit.INCH.toMeters(SwerveDesktopSim.kFieldInches);
        resync();
        pinpoint.setHeading(pinpoint.heading, AngleUnit.RADIANS);   // 換算關係照新的位置重算
    }

    public SwerveMath.Pose2d getPinpointPose() {
        return new SwerveMath.Pose2d(pinpoint.x, pinpoint.y, pinpoint.heading);
    }

    /** 回報的速度 {vx, vy, omega}（m/s、rad/s）；斷線時是 0 */
    public double[] getPinpointVelocity() {
        return new double[]{pinpoint.velX, pinpoint.velY, pinpoint.velOmega};
    }

    public String getPinpointStatus() {
        return pinpoint.status.name();
    }

    /** OpMode 結束時 SDK 會把所有馬達、伺服歸零 */
    public void stopAll() {
        Arrays.fill(commandedDrive, 0.0);
        Arrays.fill(commandedTurn, 0.0);
        physics.turretPower = second.turretPower = physics.extraAmps = 0.0;
        physics.flywheelEnabled = second.flywheelEnabled = false;
        physics.feeding = false;
    }

    /** Pinpoint 取樣：里程輪量「車身前後、左右各走多少」，再用朝向換成場地位移 */
    private void samplePinpoint() {
        double[] moved = throughPods(physics.x - lastX, physics.y - lastY, physics.headingRad - lastHeading);
        double[] speed = throughPods(physics.vx, physics.vy, physics.omega);
        lastX = physics.x;
        lastY = physics.y;
        lastHeading = physics.headingRad;
        sensedX += moved[0];
        sensedY += moved[1];
        sensedHeading = physics.headingRad;
        sensedVx = speed[0] + random.nextGaussian() * velNoiseMps;
        sensedVy = speed[1] + random.nextGaussian() * velNoiseMps;
        sensedOmega = physics.omega + random.nextGaussian() * velNoiseMps;
    }

    /** 場地向量經過兩顆里程輪之後的樣子（方向設反的那顆會變號） */
    private double[] throughPods(double fieldX, double fieldY, double turnRad) {
        double cos = Math.cos(physics.headingRad), sin = Math.sin(physics.headingRad);
        int signX = xPodReversed != xPodFlipped ? -1 : 1, signY = yPodReversed != yPodFlipped ? -1 : 1;
        double forward = (fieldX * cos + fieldY * sin) * signX + turnRad * (xPodOffsetMm - signX * trueXPodOffsetMm) / 1000.0;
        double left = (-fieldX * sin + fieldY * cos) * signY - turnRad * (yPodOffsetMm - signY * trueYPodOffsetMm) / 1000.0;
        return new double[]{forward * cos - left * sin, forward * sin + left * cos};
    }

    public double getDrivePower(int pod) {
        return commandedDrive[pod];
    }

    public double getTurnPower(int pod) {
        return commandedTurn[pod];
    }

    // =====================================================================
    // 4. HardwareMap 介面
    // =====================================================================

    @Override
    public <T> T get(Class<? extends T> type, String name) {
        Object device = devices.get(name);
        if (device == null) throw new IllegalArgumentException("模擬器沒有這個硬體：" + name);
        return type.cast(device);
    }

    /** 跟真的一樣：找不到、或種類不對就回傳 null */
    @Override
    public <T> T tryGet(Class<? extends T> type, String name) {
        Object device = devices.get(name);
        return type.isInstance(device) ? type.cast(device) : null;
    }

    @Override
    public <T> List<T> getAll(Class<? extends T> type) {
        return new ArrayList<>();
    }

    private Object driveCall(int pod, Method method, Object[] args) {
        switch (method.getName()) {
            case "setPower":
                commandedDrive[pod] = (Double) args[0];
                hubWrites++;
                return null;
            case "setDirection":
                driveReversed[pod] = args[0] == DcMotorSimple.Direction.REVERSE;
                return null;
            case "setZeroPowerBehavior":
                commandedBrake[pod] = args[0] == DcMotor.ZeroPowerBehavior.BRAKE;
                hubWrites++;
                return null;
            default:
                return defaultValue(method);
        }
    }

    private Object servoCall(int pod, Method method, Object[] args) {
        switch (method.getName()) {
            case "setPower":
                commandedTurn[pod] = (Double) args[0];
                hubWrites++;
                return null;
            case "setDirection":
                servoReversed[pod] = args[0] == DcMotorSimple.Direction.REVERSE;
                return null;
            default:
                return defaultValue(method);
        }
    }

    /** 輪子角度 → 類比編碼器電壓 */
    private double encoderVolts(int pod) {
        int wheel = wiredTo[pod];
        PodConfig config = DriveConstants.kAllPods[wheel];
        double angleRad = physics.wheelAngleRad[wheel] + Math.toRadians(random.nextGaussian() * encoderNoiseDeg);
        double rawRad = Math.toRadians(config.fallbackOffsetDeg + offsetErrorDeg[wheel])
                + (config.turnServoReversed != turnMountedBackwards[wheel] ? -angleRad : angleRad);
        double turns = rawRad / (2 * Math.PI);
        double turn = turns - Math.floor(turns);
        if (360 * Math.min(turn, 1 - turn) < encoderSeamDeg && random.nextBoolean()) turn = random.nextDouble();
        if (!encoderDead[wheel]) {
            lastVolts[wheel] = config.analogMinVolts
                    + turn * (config.analogMaxVolts - config.analogMinVolts);
        }
        return lastVolts[wheel];
    }

    // =====================================================================
    // 5. 飛輪、送球、砲台
    // =====================================================================

    /** 跟 SDK 一樣：RUN_USING_ENCODER 時 setPower(0) 是「目標轉速 0」，會急煞 */
    private static Object flywheelCall(RobotPhysics physics, Method method, Object[] args) {
        switch (method.getName()) {
            case "setMode":
                physics.flywheelClosedLoop = args[0] == DcMotor.RunMode.RUN_USING_ENCODER;
                return null;
            case "setPIDFCoefficients":
                PIDFCoefficients pidf = (PIDFCoefficients) args[1];
                physics.flywheelP = pidf.p;
                physics.flywheelF = pidf.f;
                return null;
            case "setPower":
                physics.flywheelPower = (Double) args[0];
                physics.flywheelTargetTicksPerSec = 0.0;
                physics.flywheelEnabled = true;
                return null;
            case "setVelocity":
                physics.flywheelTargetTicksPerSec = (Double) args[0];
                physics.flywheelEnabled = true;
                return null;
            case "setMotorDisable":
                physics.flywheelEnabled = false;
                return null;
            case "getVelocity":
                return physics.flywheelMeasuredTicksPerSec;
            default:
                return defaultValue(method);
        }
    }

    /** 砲台角度 → 類比編碼器電壓 */
    private double turretVolts(TurretConfig config, RobotPhysics body) {
        if (turretEncoderDead) return 0.0;
        double angleRad = body.turretAngleRad + Math.toRadians(random.nextGaussian() * encoderNoiseDeg);
        double turns = (Math.toRadians(config.encoderOffsetDeg + turretMountErrorDeg)
                + angleRad * TurretConstants.kEncoderGearRatio * config.encoderDirection) / (2 * Math.PI);
        return TurretConstants.kAnalogMinVolts + (turns - Math.floor(turns))
                * (TurretConstants.kAnalogMaxVolts - TurretConstants.kAnalogMinVolts);
    }

    // =====================================================================
    // 6. 假 Pinpoint
    // =====================================================================

    /** 介面跟真的一樣 */
    private final class SimPinpoint extends GoBildaPinpointDriver {
        private double frameRotRad, frameX, frameY;   // 物理座標 → 回報座標
        private double x, y, heading, velX, velY, velOmega;
        private DeviceStatus status = DeviceStatus.READY;

        SimPinpoint() {
            super(proxy(I2cDeviceSynchSimple.class, (o, m, a) ->
                    m.getReturnType() == byte[].class ? new byte[(Integer) a[1]] : defaultValue(m)), false);
        }

        @Override
        public void update() {
            onPinpointRead.run();
            // ! 新韌體讀取失敗時，SDK 的 driver 會得到全 0，狀態變成 NOT_READY
            if (pinpointDead) {
                x = y = heading = velX = velY = velOmega = 0;
                status = DeviceStatus.NOT_READY;
                return;
            }
            if (pinpointRebooted) {
                pinpointRebooted = false;
                setOffsets(0, 0, DistanceUnit.MM);
                setEncoderDirections(EncoderDirection.FORWARD, EncoderDirection.FORWARD);
                frameRotRad = -sensedHeading;
                frameX = -(sensedX * Math.cos(frameRotRad) - sensedY * Math.sin(frameRotRad));
                frameY = -(sensedX * Math.sin(frameRotRad) + sensedY * Math.cos(frameRotRad));
            }
            heading = sensedHeading + frameRotRad;
            velOmega = sensedOmega;
            if (podsUnplugged) {
                velX = velY = 0;
                status = DeviceStatus.FAULT_NO_PODS_DETECTED;
                return;
            }
            status = DeviceStatus.READY;
            double cos = Math.cos(frameRotRad), sin = Math.sin(frameRotRad);
            x = frameX + sensedX * cos - sensedY * sin;
            y = frameY + sensedX * sin + sensedY * cos;
            velX = sensedVx * cos - sensedVy * sin;
            velY = sensedVx * sin + sensedVy * cos;
        }

        @Override
        public DeviceStatus getDeviceStatus() {
            return status;
        }

        @Override
        public double getPosX(DistanceUnit unit) {
            return unit.fromMeters(x);
        }

        @Override
        public double getPosY(DistanceUnit unit) {
            return unit.fromMeters(y);
        }

        @Override
        public double getHeading(AngleUnit unit) {
            return unit.fromRadians(heading);
        }

        @Override
        public double getVelX(DistanceUnit unit) {
            return unit.fromMeters(velX);
        }

        @Override
        public double getVelY(DistanceUnit unit) {
            return unit.fromMeters(velY);
        }

        @Override
        public double getHeadingVelocity(UnnormalizedAngleUnit unit) {
            return unit.fromRadians(velOmega);
        }

        @Override
        public void setPosX(double value, DistanceUnit unit) {
            frameX += unit.toMeters(value) - x;
            x = unit.toMeters(value);
        }

        @Override
        public void setPosY(double value, DistanceUnit unit) {
            frameY += unit.toMeters(value) - y;
            y = unit.toMeters(value);
        }

        @Override
        public void setHeading(double value, AngleUnit unit) {
            frameRotRad = unit.toRadians(value) - sensedHeading;
            heading = unit.toRadians(value);
            frameX = x - (sensedX * Math.cos(frameRotRad) - sensedY * Math.sin(frameRotRad));
            frameY = y - (sensedX * Math.sin(frameRotRad) + sensedY * Math.cos(frameRotRad));
        }

        @Override
        public void setOffsets(double xOffset, double yOffset, DistanceUnit unit) {
            xPodOffsetMm = unit.toMm(xOffset);
            yPodOffsetMm = unit.toMm(yOffset);
        }

        @Override
        public void setEncoderResolution(GoBildaOdometryPods pods) {
        }

        @Override
        public void setEncoderDirections(EncoderDirection xDirection, EncoderDirection yDirection) {
            xPodFlipped = xDirection != GyroConstants.kPinpointXPodDirection;
            yPodFlipped = yDirection != GyroConstants.kPinpointYPodDirection;
        }

        @Override
        public void recalibrateIMU() {
        }

        @Override
        public void resetPosAndIMU() {
            x = y = 0;
            setHeading(0, AngleUnit.RADIANS);
        }
    }

    // =====================================================================
    // 7. 工具方法
    // =====================================================================

    @SuppressWarnings("unchecked")
    private static <T> T proxy(Class<T> type, InvocationHandler handler) {
        return (T) Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, handler);
    }

    /** 沒有特別處理的方法一律回傳 0 / false / null */
    private static Object defaultValue(Method method) {
        Class<?> type = method.getReturnType();
        if (type == boolean.class) return false;
        if (type == int.class) return 0;
        if (type == double.class) return 0.0;
        return null;
    }

    /** 假 Context：Saved Preferences 一開始是空的，offset 用 Constants 的備用值 */
    private static final class SimContext extends Context {
        @Override
        public SharedPreferences getSharedPreferences(String name, int mode) {
            return prefs;
        }

        /** 只記在記憶體裡：關掉模擬器就沒了（網頁「輪子零點」用） */
        private final SharedPreferences prefs = new SharedPreferences() {
            private final Map<String, Float> values = new HashMap<>();

            @Override
            public boolean contains(String key) {
                return values.containsKey(key);
            }

            @Override
            public float getFloat(String key, float defaultValue) {
                return values.getOrDefault(key, defaultValue);
            }

            @Override
            public Editor edit() {
                return new Editor() {
                    @Override
                    public Editor putFloat(String key, float value) {
                        values.put(key, value);
                        return this;
                    }

                    @Override
                    public Editor remove(String key) {
                        values.remove(key);
                        return this;
                    }

                    @Override
                    public boolean commit() {
                        return true;
                    }
                };
            }
        };
    }
}
