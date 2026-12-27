package desktopsim;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.robocol.TelemetryMessage;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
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
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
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

/**
 * 取代 Driver Hub：列出 TeamCode 裡所有 OpMode，選一個按 INIT / START / STOP，在模擬的車子上跑
 *
 * * 跑的就是裝到車上的那一份 OpMode，INIT / START / STOP 的流程也是 SDK 自己的（OpModeDriver）
 * * OpMode 每圈結束都會呼叫 telemetry.update()，在那裡等模擬走一步，控制程式與物理才會同步
 *
 * 檔案分區：
 *   1. 欄位
 *   2. 列出 OpMode
 *   3. INIT / START / STOP
 *   4. 每圈
 *   5. 程式的座標 ↔ 畫面上的場地
 *   6. 從 OpMode 裡找出輪子與路線（畫圖用）
 *   7. 內部類別：Entry、Tuner、HubTelemetry
 */
final class DriverHub implements OpModeServices {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    enum Phase { IDLE, INIT, RUNNING, STOPPING }

    // 1-1 常數
    private static final double kAutoSec = 30.0;           // 單位 s：自動時間到就停，跟 Driver Hub 的計時器一樣
    private static final double kStuckSec = 2.0;           // 單位 s：按 STOP 之後這麼久還沒停 = 程式卡住
    private static final long kLoopWaitMs = 20;            // 單位 ms：等 OpMode 跑完一圈最多多久，超過就先讓時間往前走
    private static final double kSamePlaceMeters = 0.15;   // 單位 m：程式以為的位置離車子這麼近 = 本來就接得上
    private static final double kSamePlaceRad = Math.toRadians(10.0);
    // * Swerve_Tuner 的網頁服務：8099 是啟動中心的，練習模式用 8097，這裡再換一個才不會搶
    static final int kTunerPort = Integer.getInteger("sim.hubTunerPort", 8095);
    // * 調參最多往前開 3 m、往左 1.5 m：放在角落，畫面上才看得到全程
    private static final Pose2d kTunerPlace = SwerveDesktopSim.pose(18, 30, 0);
    private static final double kTurretEndRad = Math.toRadians(175.0);   // 單位 rad：砲台兩端的擋塊，跟練習模式一樣

    // 1-2 硬體
    private final RobotPhysics physics;
    private final SimHardware hardware;
    private final Pose2d defaultPlace;                     // 程式的起點在場地外時，車子放這裡
    final HandPush hand;                                   // 調參網頁的「替我推」
    final List<Entry> entries = findOpModes();

    // 1-3 正在跑的 OpMode；停了之後畫面文字與錯誤還留著，下次 INIT 才清掉
    volatile Phase phase = Phase.IDLE;
    Entry entry;                                           // null = 還沒 INIT 過
    double phaseSec;                                       // 單位 s：進入這個階段多久
    volatile String text = "";                             // telemetry
    String error = "", notice = "";
    private OpMode opMode;
    private OpModeDriver driver;
    private boolean aligned;                               // true = Init() 跑完，車子已經放好
    boolean parked;                                        // true = OpMode 做完一圈，停在 telemetry.update() 等
    private volatile boolean stopWanted;                   // OpMode 自己要求停止
    private Semaphore arrived, go;                         // 每次 INIT 都換新的，上一個卡住的 OpMode 才不會干擾

    // 1-4 程式的座標 → 場地：先轉 frameRad，再平移
    private double frameRad, frameX, frameY;               // 單位 rad、m

    // 1-5 從 OpMode 裡找到的東西；找不到是 null 或空的，圖上就不畫
    final SwerveModule[] modules = new SwerveModule[4];
    SwerveSubsystem swerve;
    private JoystickDrive joystick;
    private Turret turret;
    private AimTarget aim;
    private final List<SegmentCommand> commands = new ArrayList<>();
    double[] pathXY = new double[0];                       // 單位 m，場地座標
    int pathVersion = 0;

    DriverHub(RobotPhysics physics, SimHardware hardware, Pose2d defaultPlace) {
        this.physics = physics;
        this.hardware = hardware;
        this.defaultPlace = defaultPlace;
        hand = new HandPush(physics);
        // * STOP 之後 OpMode 會連續讀 Pinpoint 等車子停穩；真的 I2C 讀一次約 1 ms，這裡也要花時間，模擬才來得及往前走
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

    /** 有 @TeleOp / @Autonomous、沒有 @Disabled 的類別 */
    private static List<Entry> findOpModes() {
        List<Entry> list = new ArrayList<>();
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
        hardware.turretUsed = false;
        turret = null;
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

    /** 車子放回預設位置；只有沒在跑的時候可以 */
    void resetPlace() {
        if (phase != Phase.IDLE) throw new IllegalStateException("先按 STOP，再把車子放回起點");
        frameRad = frameX = frameY = 0.0;
        pathXY = new double[0];
        pathVersion++;
        SwerveSubsystem.savePose(null);   // 重新開始一場：不清掉的話，手動會接到上一次自動結束的位置與朝向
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
        physics.turretMinRad = Double.NEGATIVE_INFINITY;
        physics.turretMaxRad = Double.POSITIVE_INFINITY;
        resetPlace();   // 調參時沒有牆，車子可能停在場地外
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

        // 4-1 放行，等它做完這一圈；上一圈就沒做完的（在 sleep、在算路線）不等，時間照樣走
        long waitMs = parked ? kLoopWaitMs : 0;
        if (parked) go.release();
        parked = waitForLoop(waitMs);
        if (phase == Phase.STOPPING && parked) {
            go.release();   // 按 STOP 的瞬間剛好停進來的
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

    /**
     * INIT 做完後決定車子放哪裡：
     *   接得上（自動 → 手動）           → 不動，位置誤差照實顯示
     *   程式的起點在場地裡              → 把車子搬到那裡，就像人把車子擺在起點
     *   程式的起點在場地外（例如 0, 0） → 自動放回預設位置、手動留在原地，畫面跟著平移，路線才看得到
     */
    private void align() {
        Pose2d start = hardware.getPinpointPose();
        if (isTuner()) {
            place(start, kTunerPlace);
            physics.fieldMeters = 0.0;   // 沒有牆，跟練習模式一樣：撞到牆量出來的數字會錯
            physics.turretMinRad = -kTurretEndRad;
            physics.turretMaxRad = kTurretEndRad;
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

    private static boolean isInsideField(Pose2d pose) {
        double low = RobotPhysics.kRobotHalfMeters - 0.02;
        double high = DistanceUnit.INCH.toMeters(SwerveDesktopSim.kFieldInches) - low;
        return pose.getX() > low && pose.getX() < high && pose.getY() > low && pose.getY() < high;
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
        turret = null;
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
        if (object instanceof Turret) turret = (Turret) object;
        if (object instanceof AimTarget) aim = (AimTarget) object;
        if (object instanceof SegmentCommand) commands.add((SegmentCommand) object);
        // 6-3 繼續往欄位裡找；只看 TeamCode 與 Pedro 的類別
        for (Class<?> type = object.getClass(); type != null; type = type.getSuperclass()) {
            if (type == Tuner.class) continue;   // 它的欄位都在 SwerveTuner 裡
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

    /** OpMode 的砲台要轉到哪裡 (deg)；不知道是 NaN，圖上不畫。調參時常常是直接給功率，沒有目標 */
    double getTurretTargetDeg() {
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
        // shortcut: FIELD_ANGLE 只看 Pinpoint 有沒有連線；目前沒有 OpMode 用到，要用時改看 AimTarget.hasHeading()
        boolean aiming = mode.equals("ROBOT_ANGLE")
                || mode.equals("FIELD_ANGLE") && hardware.getPinpointStatus().equals("READY")
                || mode.equals("AUTO_AIM") && aim != null && aim.hasSolution();
        return aiming ? turret.getTargetDeg() : Double.NaN;
    }

    /** 這一圈程式要求的車速 (m/s)；不知道（Pedro、測試 OpMode）是 NaN，圖上不畫 */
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
            this.name = name.isEmpty() ? type.getSimpleName() : name;   // 跟 Driver Hub 一樣：沒寫名稱就用類別名稱
            this.group = group;
            this.autonomous = autonomous;
        }
    }

    /** 真正的 Swerve_Tuner，只換掉 port；它好幾圈才更新一次畫面文字，所以改在每圈最前面對時 */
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

        // shortcut: LinearOpMode 靠它自己呼叫 telemetry.update() 對時；迴圈裡沒寫 update() 的會空轉，車子照樣動但控制圈數不準
        @Override
        public boolean update() {
            boolean sent = super.update();
            // * 一般 OpMode 只算 SDK 在每圈最後呼叫的那次，自己在 loop() 裡多呼叫幾次不會變慢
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
