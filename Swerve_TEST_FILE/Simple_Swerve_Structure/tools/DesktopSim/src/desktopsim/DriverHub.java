package desktopsim;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.robocol.TelemetryMessage;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeServices;
import org.firstinspires.ftc.robotcore.internal.opmode.TelemetryImpl;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathSegment;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.SegmentCommand;
import org.firstinspires.ftc.teamcode.Swerve.core.teleop.JoystickDrive;
import org.firstinspires.ftc.teamcode.Swerve.core.tuning.SwerveTuner;
import org.firstinspires.ftc.teamcode.arch.utils.LiveTune;
import org.firstinspires.ftc.teamcode.robot.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Set;
import java.util.concurrent.Semaphore;
import java.util.concurrent.TimeUnit;

import dalvik.system.DexFile;

/** 取代 Driver Hub：列出 TeamCode 裡所有 OpMode，選一個按 INIT / START / STOP，在模擬的車子上跑 */
final class DriverHub implements OpModeServices {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    enum Phase { IDLE, INIT, RUNNING, STOPPING }

    // 1-1 常數
    private static final double kAutoSec = 30.0;           // 自動時間到就停
    private static final double kStuckSec = 2.0;
    private static final long kLoopWaitMs = 20;
    private static final double kSamePlaceMeters = 0.15;
    private static final double kSamePlaceRad = Math.toRadians(10.0);
    static final int kTunerPort = Integer.getInteger("sim.hubTunerPort", 8095);
    private static final Pose2d kTunerPlace = SwerveDesktopSim.pose(18, 30, 0);

    // 1-2 硬體
    private final RobotPhysics physics;
    private final SimHardware hardware;
    private final Pose2d defaultPlace;
    final HandPush hand;                                   // 調參網頁的「替我推」
    final List<Entry> entries = findOpModes();

    // 1-3 正在跑的 OpMode
    volatile Phase phase = Phase.IDLE;
    Entry entry;                                           // null = 還沒 INIT 過
    double phaseSec;                                       // 進入這個階段多久
    volatile String text = "";                             // telemetry
    String error = "", notice = "";
    OpMode opMode;
    private OpModeDriver driver;
    private boolean aligned;                               // true = Init() 跑完
    boolean parked;                                        // true = OpMode 做完一圈
    private volatile boolean stopWanted;                   // OpMode 自己要求停止
    private Semaphore arrived, go;

    // 1-4 程式的座標 → 場地：先轉 frameRad，再平移
    private double frameRad, frameX, frameY;

    // 1-5 從 OpMode 裡找到的東西
    final SwerveModule[] modules = new SwerveModule[4];
    SwerveSubsystem swerve;
    private JoystickDrive joystick;
    private Turret turret, secondTurret;   // 第二座：單砲台是 null
    private AimTarget aim;
    private final List<SegmentCommand> commands = new ArrayList<>();
    double[] pathXY = new double[0];                       // 單位 m，場地座標
    int pathVersion = 0;

    DriverHub(RobotPhysics physics, SimHardware hardware, Pose2d defaultPlace) {
        this.physics = physics;
        this.hardware = hardware;
        this.defaultPlace = defaultPlace;
        hand = new HandPush(physics);
        hardware.onPinpointRead = () -> {
            if (phase != Phase.STOPPING) return;
            try {
                Thread.sleep(1);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        };
    }

    // =====================================================================
    // 2. 列出 OpMode
    // =====================================================================

    /** 跟 SDK 開機時一樣：這台車自己登記的，加上有 @TeleOp / @Autonomous、沒有 @Disabled 的類別 */
    private static List<Entry> findOpModes() {
        List<Entry> list = new ArrayList<>();
        RobotConfig.registerOpModes(new OpModeManager() {
            @Override
            public void register(OpModeMeta meta, Class<? extends OpMode> type) {
                list.add(new Entry(type, meta.name, meta.group, meta.flavor == OpModeMeta.Flavor.AUTONOMOUS));
            }

            @Override
            public void register(String name, Class<? extends OpMode> type) {
                throw new UnsupportedOperationException("模擬器只認得 register(OpModeMeta, Class)");
            }

            @Override
            public void register(String name, OpMode opMode) {
                throw new UnsupportedOperationException("模擬器只認得 register(OpModeMeta, Class)");
            }

            @Override
            public void register(OpModeMeta meta, OpMode opMode) {
                throw new UnsupportedOperationException("模擬器只認得 register(OpModeMeta, Class)");
            }
        });
        try {
            for (String name : Collections.list(new DexFile("").entries())) {
                if (!name.startsWith("org.firstinspires.ftc.teamcode.")) continue;
                Class<?> type = Class.forName(name, false, DriverHub.class.getClassLoader());
                if (!OpMode.class.isAssignableFrom(type) || type.isAnnotationPresent(Disabled.class)) continue;
                TeleOp tele = type.getAnnotation(TeleOp.class);
                Autonomous auto = type.getAnnotation(Autonomous.class);
                if (auto != null) list.add(new Entry(type, auto.name(), auto.group(), true));
                else if (tele != null) list.add(new Entry(type == SwerveTuner.class ? Tuner.class : type, tele.name(), tele.group(), false));
            }
        } catch (IOException | ClassNotFoundException e) {
            throw new IllegalStateException("列不出 OpMode", e);
        }
        list.sort(Comparator.comparing((Entry e) -> e.group).thenComparing(e -> e.name));
        return list;
    }

    // =====================================================================
    // 3. INIT / START / STOP
    // =====================================================================

    void init(int index) {
        if (phase != Phase.IDLE) throw new IllegalStateException("先按 STOP，才能 INIT 另一個");
        if (index < 0 || index >= entries.size()) throw new IllegalArgumentException("沒有這個 OpMode");
        entry = entries.get(index);
        text = error = notice = "";
        RobotLog.clearGlobalWarningMsg();
        aligned = parked = stopWanted = false;
        turret = secondTurret = null;
        aim = null;
        arrived = new Semaphore(0);
        go = new Semaphore(0);
        try {
            opMode = (OpMode) entry.type.getDeclaredConstructor().newInstance();
        } catch (ReflectiveOperationException | LinkageError e) {
            error = describe(e.getCause() != null ? e.getCause() : e);
            return;
        }
        driver = new OpModeDriver(opMode, hardware, new HubTelemetry(opMode, arrived, go), this);
        setPhase(Phase.INIT);
        driver.init();
    }

    void start() {
        if (phase != Phase.INIT || !aligned) throw new IllegalStateException("先按 INIT，等它準備好再按 START");
        setPhase(Phase.RUNNING);
        driver.start();
    }

    void stop() {
        if (phase != Phase.INIT && phase != Phase.RUNNING) return;
        setPhase(Phase.STOPPING);   // ! 要在放行之前改，OpMode 才不會又停下來等
        driver.requestStop();
        if (parked) go.release();
        parked = false;
    }

    /** 車子放回預設位置 */
    void resetPlace() {
        if (phase != Phase.IDLE) throw new IllegalStateException("先按 STOP，再把車子放回起點");
        frameRad = frameX = frameY = 0.0;
        pathXY = new double[0];
        pathVersion++;
        SwerveSubsystem.savePose(null);
        hardware.moveTo(defaultPlace.getX(), defaultPlace.getY(), defaultPlace.getHeading());
    }

    private void setPhase(Phase next) {
        phase = next;
        phaseSec = 0.0;
    }

    /** OpMode 的執行緒結束了：跟 SDK 一樣把所有馬達歸零 */
    private void finish() {
        Throwable thrown = driver.getError();
        if (thrown != null) error = describe(thrown);
        else if (phase != Phase.STOPPING) notice = "OpMode 自己結束了；不是故意的話，看執行視窗有沒有錯誤訊息";
        driver.close();
        hardware.stopAll();
        setPhase(Phase.IDLE);
        if (!isTuner()) return;
        resetPlace();
    }

    /** 錯誤訊息 + 出錯的是 TeamCode 哪一行 */
    private static String describe(Throwable thrown) {
        thrown.printStackTrace();
        for (StackTraceElement line : thrown.getStackTrace()) {
            if (line.getClassName().startsWith("org.firstinspires.ftc.teamcode")) {
                return thrown + "（" + line.getFileName() + " 第 " + line.getLineNumber() + " 行）";
            }
        }
        return thrown.toString();
    }

    // =====================================================================
    // 4. 每圈
    // =====================================================================

    /** 模擬每走一步之前呼叫：讓 OpMode 剛好跑一圈 */
    void step(double dtSec, Gamepad gamepad1, Gamepad gamepad2) {
        if (phase == Phase.IDLE) return;
        phaseSec += dtSec;
        if (isTuner()) hand.step(dtSec);
        driver.update(gamepad1, gamepad2);

        // 4-1 放行，等它做完這一圈
        long waitMs = parked ? kLoopWaitMs : 0;
        if (parked) go.release();
        parked = waitForLoop(waitMs);
        if (phase == Phase.STOPPING && parked) {
            go.release();
            parked = false;
        }

        // 4-2 結束了，或時間到
        if (driver.isFinished()) {
            finish();
        } else if (stopWanted) {
            stop();
        } else if (phase == Phase.RUNNING && entry.autonomous && phaseSec >= kAutoSec) {
            notice = "自動 30 秒到，已停止";
            stop();
        } else if (phase == Phase.STOPPING && phaseSec > kStuckSec) {
            error = "按了 STOP 卻停不下來：迴圈裡要檢查 opModeIsActive()，也不能一直卡在 while。要重開模擬器才能繼續";
            hardware.stopAll();
        }

        // 4-3 第一次停下來 = Init() 做完了，這時才知道程式以為車子在哪裡
        if (parked && !aligned) {
            align();
            aligned = true;
        }
    }

    private boolean waitForLoop(long waitMs) {
        try {
            return arrived.tryAcquire(waitMs, TimeUnit.MILLISECONDS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return false;
        }
    }

    /** true = INIT 做完了，可以按 START */
    boolean isReady() {
        return phase == Phase.INIT && aligned;
    }

    private boolean isTuner() {
        return entry != null && entry.type == Tuner.class;
    }

    /** true = Swerve_Tuner 的網頁服務開著，調參網頁要改接這台車 */
    boolean isTunerOnline() {
        return isTuner() && (isReady() || phase == Phase.RUNNING);
    }

    boolean isActive() {
        return phase != Phase.IDLE;
    }

    /** SDK 送出畫面文字時呼叫（OpMode 的執行緒） */
    @Override
    public void refreshUserTelemetry(TelemetryMessage message, double intervalSec) {
        text = String.join("\n", message.getDataStrings().values());
    }

    @Override
    public void requestOpModeStop(OpMode which) {
        if (which == opMode) stopWanted = true;
    }

    // =====================================================================
    // 5. 程式的座標 ↔ 畫面上的場地
    // =====================================================================

    /** INIT 做完後決定車子放哪裡 */
    private void align() {
        Pose2d start = hardware.getPinpointPose();
        if (isTuner()) {
            place(start, kTunerPlace);
            physics.fieldMeters = 0.0;
            findParts();
            return;
        }
        Pose2d shown = toField(start.getX(), start.getY(), start.getHeading());
        boolean samePlace = Math.hypot(shown.getX() - physics.x, shown.getY() - physics.y) < kSamePlaceMeters
                && Math.abs(SwerveMath.angleWrapRad(shown.getHeading() - physics.headingRad)) < kSamePlaceRad;
        if (entry.autonomous || !samePlace) {
            boolean inside = isInsideField(start);
            place(start, inside ? start : entry.autonomous ? defaultPlace
                    : new Pose2d(physics.x, physics.y, physics.headingRad));
            if (!inside && !entry.autonomous && LiveTune.isOn()) placeCar(toInches(physics.x), toInches(physics.y), Math.toDegrees(physics.headingRad));
        }
        findParts();
    }

    /** 把車子搬到 place（場地座標），並記住它對應到程式的 start */
    private void place(Pose2d start, Pose2d place) {
        hardware.moveTo(place.getX(), place.getY(), place.getHeading());
        frameRad = place.getHeading() - start.getHeading();
        double cos = Math.cos(frameRad), sin = Math.sin(frameRad);
        frameX = place.getX() - (start.getX() * cos - start.getY() * sin);
        frameY = place.getY() - (start.getX() * sin + start.getY() * cos);
    }

    /** 把車子搬到場地上的這裡（單位 in、deg），程式也知道 */
    void placeCar(double xInches, double yInches, double headingDeg) {
        LiveTune.set("pose", xInches + "," + yInches + "," + headingDeg);
        double x = DistanceUnit.INCH.toMeters(xInches), y = DistanceUnit.INCH.toMeters(yInches);
        hardware.moveTo(x, y, Math.toRadians(headingDeg));
        frameRad = frameX = frameY = 0.0;   // 程式的座標從此就是場地座標
    }

    private static double toInches(double meters) {
        return DistanceUnit.METER.toInches(meters);
    }

    private static boolean isInsideField(Pose2d pose) {
        return RobotPhysics.isInsideField(pose.getX(), pose.getY(), pose.getHeading(), DistanceUnit.INCH.toMeters(SwerveDesktopSim.kFieldInches));
    }

    private Pose2d toField(double x, double y, double headingRad) {
        double cos = Math.cos(frameRad), sin = Math.sin(frameRad);
        return new Pose2d(frameX + x * cos - y * sin, frameY + x * sin + y * cos, headingRad + frameRad);
    }

    /** 程式以為車子在哪裡（場地座標） */
    Pose2d getSeenPose() {
        Pose2d pose = hardware.getPinpointPose();
        return toField(pose.getX(), pose.getY(), pose.getHeading());
    }

    // =====================================================================
    // 6. 從 OpMode 裡找出輪子與路線（畫圖用）
    // =====================================================================

    /** 不用改 OpMode：順著它的欄位往下找，底盤是自寫的或 Pedro 的都找得到 */
    private void findParts() {
        swerve = null;
        joystick = null;
        turret = secondTurret = null;
        aim = null;
        commands.clear();
        Arrays.fill(modules, null);
        List<double[]> pedroPoints = new ArrayList<>();
        search(opMode, Collections.newSetFromMap(new IdentityHashMap<>()), pedroPoints);

        List<PathSegment> segments = new ArrayList<>();
        for (SegmentCommand command : commands) segments.add(command.segment);
        double[] outline = PathSegment.outline(segments);
        for (int i = 0; i + 1 < outline.length; i += 2) pedroPoints.add(new double[]{outline[i], outline[i + 1]});
        pathXY = new double[2 * pedroPoints.size()];
        for (int i = 0; i < pedroPoints.size(); i++) {
            Pose2d point = toField(pedroPoints.get(i)[0], pedroPoints.get(i)[1], 0.0);
            pathXY[2 * i] = point.getX();
            pathXY[2 * i + 1] = point.getY();
        }
        pathVersion++;
    }

    private void search(Object object, Set<Object> seen, List<double[]> pedroPoints) {
        if (object == null || !seen.add(object)) return;
        // 6-1 清單、陣列：看裡面每一個
        if (object instanceof Iterable) {
            for (Object item : (Iterable<?>) object) search(item, seen, pedroPoints);
            return;
        }
        if (object instanceof Object[]) {
            for (Object item : (Object[]) object) search(item, seen, pedroPoints);
            return;
        }
        // 6-2 找到了
        if (object instanceof SwerveModule) {
            for (int i = 0; i < 4; i++) {
                if (DriveConstants.kAllPods[i].podName.equals(((SwerveModule) object).getName())) modules[i] = (SwerveModule) object;
            }
            return;
        }
        if (object instanceof Path) {
            for (int i = 0; i <= 20; i++) {
                Pose pose = ((Path) object).get(i / 20.0);   // Pedro 用 in
                pedroPoints.add(new double[]{DistanceUnit.INCH.toMeters(pose.x()), DistanceUnit.INCH.toMeters(pose.y())});
            }
            return;
        }
        if (object instanceof SwerveSubsystem) swerve = (SwerveSubsystem) object;
        if (object instanceof JoystickDrive) joystick = (JoystickDrive) object;
        if (object instanceof Turret) {
            if (turret == null || TurretConstants.kTurrets.length < 2 || ((Turret) object).getConfig() != TurretConstants.kTurrets[1]) turret = (Turret) object;
            else secondTurret = (Turret) object;
        }
        if (object instanceof AimTarget) aim = (AimTarget) object;
        if (object instanceof SegmentCommand) commands.add((SegmentCommand) object);
        // 6-3 繼續往欄位裡找
        for (Class<?> type = object.getClass(); type != null; type = type.getSuperclass()) {
            if (type == Tuner.class) continue;
            if (!type.getName().startsWith("org.firstinspires.ftc.teamcode") && !type.getName().startsWith("com.pedropathing")) return;
            for (Field field : type.getDeclaredFields()) {
                if (Modifier.isStatic(field.getModifiers()) || field.getType().isPrimitive()) continue;
                try {
                    field.setAccessible(true);
                    search(field.get(object), seen, pedroPoints);
                } catch (IllegalAccessException e) {
                    throw new IllegalStateException(e);
                }
            }
        }
    }

    /** OpMode 的砲台要轉到哪裡 (deg) */
    double getTurretTargetDeg() {
        return targetDeg(turret);
    }

    double getSecondTurretTargetDeg() {
        return targetDeg(secondTurret);
    }

    /** OpMode 現在算得出瞄準結果的 AimTarget；沒有就是 null */
    AimTarget getSolvedAim() {
        return aim != null && aim.hasSolution() ? aim : null;
    }

    /** OpMode 的砲台瞄場地上的哪一點 {x, y}（in）；沒有在瞄準時是 NaN */
    double[] getTurretAimInches() {
        return aimInches(turret);
    }

    double[] getSecondTurretAimInches() {
        return aimInches(secondTurret);
    }

    private double[] aimInches(Turret turret) {
        return turret == null || getSolvedAim() == null ? new double[]{Double.NaN, Double.NaN} : turret.getTarget().getPoint();
    }

    private double targetDeg(Turret turret) {
        if (turret == null || isTuner() || phase != Phase.RUNNING) return Double.NaN;
        // ! 沒有目標時 getTargetDeg() 還是上一次的角度，要看 Turret 現在的模式才知道有沒有在瞄準
        String mode;
        try {
            Field field = Turret.class.getDeclaredField("mode");
            field.setAccessible(true);
            mode = String.valueOf(field.get(turret));
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException(e);
        }
        boolean aiming = mode.equals("ROBOT_ANGLE")
                || mode.equals("FIELD_ANGLE") && hardware.getPinpointStatus().equals("READY")
                || mode.equals("AUTO_AIM") && aim != null && aim.hasSolution();
        return aiming ? turret.getTargetDeg() : Double.NaN;
    }

    /**
     * 模擬的砲台現在幾度 (deg，-180 ~ 180)，跟 getTurretTargetDeg() 比
     * ! 要扣掉「目標角度修正」，不然修正 3° 以上時，畫面會一直說砲台還在轉
     */
    double getTurretDeg(double physicalRad) {
        return withoutTrimDeg(turret, physicalRad);
    }

    double getSecondTurretDeg(double physicalRad) {
        return withoutTrimDeg(secondTurret, physicalRad);
    }

    private static double withoutTrimDeg(Turret turret, double physicalRad) {
        double trimDeg = turret == null ? 0.0 : turret.getAngleTrimDeg();
        return Math.toDegrees(SwerveMath.angleWrapRad(physicalRad - Math.toRadians(trimDeg)));
    }

    /** 這一圈程式要求的車速 (m/s) */
    double getRequestedMps() {
        if (phase != Phase.RUNNING) return 0.0;
        if (joystick != null) return Math.hypot(joystick.vxMps, joystick.vyMps);
        double plannedMps = commands.isEmpty() ? Double.NaN : 0.0;
        for (SegmentCommand command : commands) {
            if (command.isStarted()) plannedMps = command.isFinished() ? 0.0 : Math.abs(command.getFollower().getPlannedMps());
        }
        return plannedMps;
    }

    // =====================================================================
    // 7. 內部類別
    // =====================================================================

    static final class Entry {
        final Class<?> type;
        final String name, group;
        final boolean autonomous;

        Entry(Class<?> type, String name, String group, boolean autonomous) {
            this.type = type;
            this.name = name.isEmpty() ? type.getSimpleName() : name;
            this.group = group;
            this.autonomous = autonomous;
        }
    }

    /** 真正的 Swerve_Tuner，只換掉 port */
    static final class Tuner extends SwerveTuner {
        @Override
        protected void beforeLoop() {
            ((HubTelemetry) telemetry).waitForNextLoop();
        }

        @Override
        protected int httpPort() {
            return kTunerPort;
        }

        @Override
        protected boolean isSimulated() {
            return true;
        }
    }

    /** SDK 的 Telemetry，多做一件事：每圈結束時停下來，等模擬往前走一步 */
    private final class HubTelemetry extends TelemetryImpl {
        private final boolean linear, tuner;
        private final Semaphore myArrived, myGo;

        HubTelemetry(OpMode opMode, Semaphore arrived, Semaphore go) {
            super(opMode);
            linear = opMode instanceof LinearOpMode;
            tuner = opMode instanceof Tuner;
            myArrived = arrived;
            myGo = go;
        }

        @Override
        public boolean update() {
            boolean sent = super.update();
            boolean loopEnd = !tuner && (linear || StackWalker.getInstance().walk(
                    frames -> frames.limit(6).anyMatch(f -> f.getMethodName().equals("internalPostUserCode"))));
            if (loopEnd) waitForNextLoop();
            return sent;
        }

        /** 停在這裡，等模擬往前走一步 */
        void waitForNextLoop() {
            if (phase == Phase.STOPPING || myGo != go) return;
            myArrived.release();
            try {
                myGo.acquire();
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();   // 按了 STOP
            }
        }
    }
}
