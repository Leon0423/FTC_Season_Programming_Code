package desktopsim;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.sun.net.httpserver.HttpServer;
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Swerve.core.tuning.SwerveTuner;

import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.net.InetAddress;
import java.net.InetSocketAddress;

/**
 * 調參網頁的練習模式：在電腦上跑真正的 SwerveTuner OpMode，車子換成模擬的
 * ! 這裡調出來的數字不能抄回 Constants：模擬的伺服與馬達只是推測值
 */
public final class TunerSim extends SwerveTuner {

    // =====================================================================
    // 1. 常數與欄位
    // =====================================================================

    private static final double kLoopSec = 0.012;
    private static final long kInitMillis = 1500;        // 單位 ms
    private static final double kSpeed = Double.parseDouble(System.getProperty("sim.speed", "1"));
    private static final int kPort = Integer.getInteger("sim.port", kHttpPort);
    private static final int kHandPort = Integer.getInteger("sim.handPort", 8098);

    private final RobotPhysics physics = new RobotPhysics();
    private final SimHardware hardware = new SimHardware(physics, 1);
    private final long startNanos = System.nanoTime();
    private final HandPush hand = new HandPush(physics);

    private TunerSim() {
        hardware.trueXPodOffsetMm += 6.0;
        hardware.trueYPodOffsetMm -= 9.0;
        hardware.turretMountErrorDeg = 300.0;
        physics.turretMinRad = Math.toRadians(-175.0);
        physics.turretMaxRad = Math.toRadians(175.0);
        physics.turretAngleRad = Math.toRadians(25.0);
        hardwareMap = hardware;
        telemetry = silentTelemetry();
    }

    // =====================================================================
    // 2. 主程式
    // =====================================================================

    public static void main(String[] args) throws Exception {
        keepTimerPrecise();
        TunerSim opMode = new TunerSim();
        opMode.listenForHand();

        // 2-1 替 Driver Station 按 START
        Thread driverStation = new Thread(() -> {
            sleepMillis(kInitMillis);
            pressStart(opMode);
            System.out.println("練習模式：用瀏覽器開 http://localhost:" + kPort + "（Ctrl+C 結束）");
        });
        driverStation.setDaemon(true);
        driverStation.start();
        opMode.runOpMode();
    }

    /**
     * ! Windows 11 會對背景程式省電限速：睡 1 ms 實際睡 15 ms，畫面更新率掉到三分之一以下
     * 功能：叫 Windows 不要限這個程式（ControlMask 1 = 降速、4 = 不理計時精度；StateMask 0 = 都關掉）
     */
    static void keepTimerPrecise() {
        if (!System.getProperty("os.name").startsWith("Windows")) return;
        try (Arena arena = Arena.ofConfined()) {
            Linker linker = Linker.nativeLinker();
            SymbolLookup kernel = SymbolLookup.libraryLookup("kernel32", arena);
            MethodHandle current = linker.downcallHandle(kernel.find("GetCurrentProcess").orElseThrow(),
                    FunctionDescriptor.of(ValueLayout.ADDRESS));
            MethodHandle set = linker.downcallHandle(kernel.find("SetProcessInformation").orElseThrow(),
                    FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                            ValueLayout.ADDRESS, ValueLayout.JAVA_INT));
            MemorySegment state = arena.allocateFrom(ValueLayout.JAVA_INT, 1, 5, 0);
            int ok = (int) set.invoke((MemorySegment) current.invoke(), 4, state, 12);   // 4 = ProcessPowerThrottling
            if (ok == 0) System.out.println("! 關不掉 Windows 的省電限速，畫面可能一頓一頓");
        } catch (Throwable e) {
            System.out.println("! 關不掉 Windows 的省電限速：" + e);
        }
    }

    /** 每圈開始讀感測器之前：讓物理往前走一圈，再等到真實時間追上 */
    @Override
    protected void beforeLoop() {
        hand.step(kLoopSec);
        hardware.advance(kLoopSec);
        long aheadNanos = (long) (physics.tSec / kSpeed * 1e9) - (System.nanoTime() - startNanos);
        sleepMillis(aheadNanos / 1_000_000);
    }

    @Override
    protected int httpPort() {
        return kPort;
    }

    @Override
    protected boolean isSimulated() {
        return true;
    }

    // =====================================================================
    // 3. 模擬用手推車、轉砲台
    // =====================================================================

    /** GET http://localhost:8098/push?forward=100 等等，見 HandPush */
    private void listenForHand() throws IOException {
        HttpServer server = HttpServer.create(new InetSocketAddress(InetAddress.getLoopbackAddress(), kHandPort), 0);
        server.createContext("/push", exchange -> {
            hand.accept(exchange.getRequestURI().getQuery());
            exchange.sendResponseHeaders(204, -1);
            exchange.close();
        });
        server.start();
    }

    // =====================================================================
    // 4. 工具方法
    // =====================================================================

    /** SDK 沒有公開的 START 方法，只能直接改欄位 */
    private static void pressStart(LinearOpMode opMode) {
        try {
            Field isStarted = Class.forName("com.qualcomm.robotcore.eventloop.opmode.OpModeInternal")
                    .getDeclaredField("isStarted");
            isStarted.setAccessible(true);
            isStarted.set(opMode, true);
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("換了 FTC SDK 版本？找不到 isStarted 欄位", e);
        }
    }

    /** 什麼都不顯示的 Telemetry */
    private static Telemetry silentTelemetry() {
        return (Telemetry) Proxy.newProxyInstance(TunerSim.class.getClassLoader(), new Class<?>[]{Telemetry.class},
                (proxy, method, values) -> method.getReturnType() == boolean.class ? (Object) false : null);
    }

    private static void sleepMillis(long millis) {
        if (millis <= 0) return;
        try {
            Thread.sleep(millis);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}
