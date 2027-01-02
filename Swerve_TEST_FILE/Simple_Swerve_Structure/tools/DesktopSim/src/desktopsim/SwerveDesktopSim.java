package desktopsim;

import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.teleop.JoystickDrive;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathBuilder;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower.AutoGains;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathSegment;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.SampledPath;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.SegmentCommand;
import org.firstinspires.ftc.teamcode.arch.utils.LiveTune;
import org.firstinspires.ftc.teamcode.robot.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.AimConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.IOException;
import java.math.BigDecimal;
import java.math.RoundingMode;
import java.net.BindException;
import java.net.InetSocketAddress;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.LongSupplier;
import java.util.stream.Collectors;

/** 電腦版 Swerve 模擬器：不接機器人，在瀏覽器裡開車、跑自動路線 */
public final class SwerveDesktopSim {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    // 1-1 常數
    private static final int kDefaultPort = 8780;          // ! 不可用 8765：那是 tools/pidf_tuner 儀表板的 port
    static final double kLoopSec = 0.012;                  // 控制程式一圈多久
    static final double kFieldInches = 144.0;
    private static final double kInputLostSec = 0.5;
    private static final double kMaxCatchUpSec = 0.1;      // 電腦卡住時最多補跑這麼久
    static final double kPushNewtons = 230.0;
    static final double kPushSec = 0.14;
    private static final double kBlockSec = 1.5;           // 「擋住」多久
    private static final int kSampleCapacity = 2500;
    private static final String kBootId = RobotConfig.current.name + System.currentTimeMillis();   // 每次打開都不同：網頁看到變了就重新整理
    static final Pose2d kTeleStart = pose(TeleOpStartConstants.kStartXInches, TeleOpStartConstants.kStartYInches, TeleOpStartConstants.kStartHeadingDeg);
    private static final int kAnimateLoops = 2;            // 畫路線的動畫：每幾圈記一點
    private static final double kAnimateMaxSec = 60.0;     // 動畫最長跑多久

    // 1-2 車子：物理 → 假硬體 → 真正的控制程式
    // ! 順序不能換：SimHardware 會把控制程式的時鐘換成模擬時間，要在 swerve、drive 之前建立
    private final RobotPhysics physics = new RobotPhysics();
    private final SimHardware hardware = new SimHardware(physics, 1);
    private final SwerveSubsystem swerve = new SwerveSubsystem(hardware);
    private final JoystickDrive drive = new JoystickDrive();

    // 1-3 時間
    private double loopSec = kLoopSec;
    private long caughtUpNanos = System.nanoTime();       // 上次推進模擬的時間
    private double playSpeed = 1.0;                        // 1 = 跟真實時間一樣快
    private boolean paused = false;
    private double owedSec = 0.0;                          // 還沒補跑的模擬時間
    private String crash = "";                             // 控制程式丟出例外時的文字

    // 1-4 手動
    private double leftX, leftY, rightX;
    private long lastInputNanos = 0;
    private boolean fieldRelative = true;
    private boolean pathCorrection = false;                // true = 跟 Swerve_PathTeleOp 一樣

    // 1-5 自動
    private boolean autoMode = false;
    private Route route = kRoutes.get(0);
    private String drawnText = "";
    private final List<Route> routes = new ArrayList<>(kRoutes);
    private final AutoGains gains = AutoGains.defaults();  // 網頁上的滑桿
    private final PedroRoute.Params pedro = new PedroRoute.Params();
    private AutoRun auto = null;                           // null = 還沒開始
    private boolean stoppedByUser = false;
    private double[] pathXY = new double[0];               // 單位 m
    private Pose2d startPose = kTeleStart;
    private int pathVersion = 0;
    private String pathError = "";

    // 1-5-1 Driver Hub：跑真正的 OpMode
    private final DriverHub hub = new DriverHub(physics, hardware, kTeleStart);
    private boolean hubMode = false;
    private static Process hubProcess;                     // 從這裡打開的啟動中心
    private final Gamepad[] pads = {new Gamepad(), new Gamepad()};   // 網頁送來的手把 1、2

    // 1-6 干擾與故障
    private double pushUntilSec, pushX, pushY;             // 推：固定力量
    private double blockUntilSec, blockX, blockY;          // 擋：把車子按在這個位置
    private final Map<String, double[]> faults = new TreeMap<>();

    // 1-6-1 砲台示意：這台車幾座就幾座（turret.kCount），各自的轉軸位置在網頁上拉
    // ! 要在 hardware 之後建立；只給手動、自動分頁用，Driver Hub 分頁顯示 OpMode 真的在轉的那幾座
    private final TurretRig[] singleTurret = {new TurretRig(TurretConstants.kMain, TurretConstants.kOffsetXInches, TurretConstants.kOffsetYInches)};
    private final TurretRig[] dualTurret = {
            new TurretRig(TurretConstants.kMain, TurretConstants.kPairA.offsetXInches, TurretConstants.kPairA.offsetYInches),
            new TurretRig(TurretConstants.kMain, TurretConstants.kPairB.offsetXInches, TurretConstants.kPairB.offsetYInches)};
    private final TurretRig[] turrets = TurretConstants.kCount == 2 ? dualTurret : singleTurret;
    private final TurretConfig[] turretConfigs = TurretConstants.kCount == 2
            ? new TurretConfig[]{TurretConstants.kPairA, TurretConstants.kPairB} : new TurretConfig[]{TurretConstants.kMain};
    private double pairGapInches = AimConstants.kPairGapInches;   // 雙點時兩點隔多遠
    private boolean twoPoints = AimConstants.kPairTwoPoints;      // 雙砲台：true = 雙點、false = 單點
    private int pairSide = 0;                              // 哪一座瞄哪一點，見 AimTarget.pickSide()
    private final AimTarget.RobotState robot = new AimTarget.RobotState();   // 程式以為車子在哪裡（in）
    private Alliance alliance = Alliance.BLUE;
    private int half = 0;

    // 1-7 圖表資料：時間、要求車速、實際車速，再來每顆輪子、每座砲台「目標角度、實際角度」（deg）
    private final double[][] samples = new double[kSampleCapacity][];
    private int sampleCount = 0;

    private final List<Slider> sliders = buildSliders();
    private final List<Slider> pedroSliders = buildPedroSliders();   // 只給自動路徑網頁

    private SwerveDesktopSim() {
        routes.add(new Route("drawn", "我畫的路線", g -> drawnRoute(drawnText, g)));
    }

    // =====================================================================
    // 2. 主程式與時間
    // =====================================================================

    /** 參數：網頁資料夾、port（可省略） */
    public static void main(String[] args) throws Exception {
        Path webDir = Paths.get(args.length > 0 ? args[0] : "web").toAbsolutePath();
        int port = args.length > 1 ? Integer.parseInt(args[1]) : kDefaultPort;

        if (System.getProperty("sim.assets") == null) {
            System.setProperty("sim.assets", webDir.resolve("../../../TeamCode/src/main/assets").normalize().toString());
        }
        TunerSim.keepTimerPrecise();
        SwerveDesktopSim sim = new SwerveDesktopSim();
        for (String key : new String[]{"driveReversed", "servoReversed", "offsetDeg", "encoderDead", "jammed", "weak"}) {
            sim.faults.put(key, new double[4]);
        }
        for (String key : new String[]{"swapped", "pinpointDead", "podsUnplugged", "xPodReversed", "yPodReversed"}) {
            sim.faults.put(key, new double[1]);
        }
        sim.swerve.setVoltageCompensation(DriveConstants.kTeleOpVoltageCompensation);
        sim.swerve.setStartPushPower(OIConstants.kTeleMaxPushPower);
        sim.place(kTeleStart);
        try {
            sim.startServer(webDir, port);
        } catch (BindException e) {
            System.out.println("port " + port + " 已經有人在用：可能模擬器已經開著，或換一個，例如 .\\run.ps1 web " + (port + 10));
            System.exit(1);
        }
        System.out.println("模擬器已啟動，用 Chrome / Edge 打開 http://localhost:" + port);

        // ! Windows 可能把沒有視窗的程式計時精度降到 15.6 ms（睡 1 ms 變 15 ms），整個模擬就一頓一頓
        // * 有一條執行緒睡著「不是 10 ms 倍數」的時間，Java 就會一直要求 1 ms 精度
        Thread timer = new Thread(() -> {
            try {
                Thread.sleep(Integer.MAX_VALUE);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        });
        timer.setDaemon(true);
        timer.start();

        long lastNanos = System.nanoTime();
        while (true) {
            Thread.sleep(4);
            long nowNanos = System.nanoTime();
            double wallSec = Math.min((nowNanos - lastNanos) / 1e9, kMaxCatchUpSec);
            lastNanos = nowNanos;
            sim.catchUp(wallSec);
        }
    }

    private synchronized void catchUp(double wallSec) {
        if (paused) return;
        caughtUpNanos = System.nanoTime();
        owedSec += wallSec * playSpeed;
        // ! OpMode 跑在自己的執行緒：電腦卡一下就一次補很多圈的話，它會以為 Pinpoint 斷線 0.2 s，所以寧可慢一點
        if (hubMode) owedSec = Math.min(owedSec, 3 * loopSec);
        while (owedSec >= loopSec && !paused) {
            owedSec -= loopSec;
            cycle();
        }
    }

    // =====================================================================
    // 3. 每圈控制
    // =====================================================================

    private void cycle() {
        double requestedMps = 0.0;
        try {
            if (hubMode) {
                if (isInputLost()) Arrays.setAll(pads, i -> new Gamepad());
                hub.step(loopSec, pads[0], pads[1]);
                requestedMps = hub.getRequestedMps();
            } else {
                swerve.periodic();
                requestedMps = autoMode ? autoLoop() : teleLoop();
            }
            stepTurrets();
        } catch (RuntimeException e) {
            crash = e.toString();
            paused = true;
            e.printStackTrace();
        }
        applyDisturbance();
        hardware.advance(loopSec);
        record(requestedMps);
    }

    /** 手動：跟 Swerve_TeleOp 2-3-1 一樣，三個軸都要加負號 */
    private double teleLoop() {
        if (isInputLost()) leftX = leftY = rightX = 0.0;
        if (swerve.isPoseLost()) drive.resetHeadingHold();
        drive.update(-leftY, -leftX, -rightX, fieldRelative, swerve.getHeading(),
                swerve.getVelXMps(), swerve.getVelYMps(), swerve.getVelOmegaRadPerSec());
        if (pathCorrection && fieldRelative && !swerve.isPoseBroken()) {
            Pose2d pose = swerve.getPose();
            drive.correctPath(pose.getX(), pose.getY(), swerve.getVelXMps(), swerve.getVelYMps());
        } else {
            drive.resetPath();
        }
        swerve.drive(drive.vxMps, drive.vyMps, drive.omegaRadPerSec, fieldRelative, drive.getControlDtSec());
        return Math.hypot(drive.vxMps, drive.vyMps);
    }

    /** 砲台示意：車子開著就一直瞄準目標 */
    private void stepTurrets() {
        if (hubMode) return;   // Driver Hub 的砲台由 OpMode 自己轉
        boolean active = !swerve.isPoseLost() && !isPoseBroken();
        Pose2d seen = swerve.getPose();
        half = AimTarget.pickHalf(toInches(seen.getX()), half);
        robot.xInches = toInches(seen.getX());
        robot.yInches = toInches(seen.getY());
        robot.headingRad = seen.getHeading();
        robot.vxInPerSec = toInches(physics.vx);
        robot.vyInPerSec = toInches(physics.vy);
        robot.omegaRadPerSec = physics.omega;
        double[] point = AimTarget.openingInHalf(alliance, half);
        double[][] points = {point, point};
        if (active && turrets.length == 2) {
            double[] a = robot.pivot(turrets[0].xInches, turrets[0].yInches), b = robot.pivot(turrets[1].xInches, turrets[1].yInches);
            double gap = twoPoints ? pairGapInches : 0.0;
            pairSide = AimTarget.pickSide(point, a, b, pairSide, gap);
            points = AimTarget.splitGoal(point, pairSide, gap);
        }
        for (int i = 0; i < turrets.length; i++) {
            TurretRig turret = turrets[i];
            if (active) {
                turret.aimAt(points[i], robot);
            } else {
                turret.turnOff();
            }
            turret.step(loopSec);
        }
    }

    /** true = Pinpoint 斷線過，還沒重設位置 */
    private boolean isPoseBroken() {
        SwerveSubsystem base = hubMode ? hub.swerve : swerve;
        return base != null && base.isPoseBroken();
    }

    private boolean isInputLost() {
        return (System.nanoTime() - lastInputNanos) / 1e9 > kInputLostSec;
    }

    private double autoLoop() {
        if (auto == null || stoppedByUser) {
            swerve.stopModules();
            return 0.0;
        }
        auto.step(loopSec);
        return auto.getPlannedMps();
    }

    /** 推、擋：把外力交給物理模型 */
    private void applyDisturbance() {
        physics.pushXNewtons = physics.pushYNewtons = 0.0;
        if (physics.tSec < pushUntilSec) {
            physics.pushXNewtons = pushX;
            physics.pushYNewtons = pushY;
        }
        if (physics.tSec < blockUntilSec) {
            physics.pushXNewtons = holdForce(blockX - physics.x, physics.vx);
            physics.pushYNewtons = holdForce(blockY - physics.y, physics.vy);
        }
    }

    /** 把車子按在原地的力量 (N)，最多 400 N */
    static double holdForce(double offMeters, double velocityMps) {
        return clamp(offMeters * 6000.0 - velocityMps * 400.0, -400.0, 400.0);
    }

    /** 記一筆圖表資料 */
    private void record(double requestedMps) {
        double[] row = new double[15];
        row[0] = physics.tSec;
        row[1] = requestedMps;
        row[2] = Math.hypot(physics.vx, physics.vy);
        for (int i = 0; i < 4; i++) {
            row[3 + 2 * i] = targetDeg(i);
            row[4 + 2 * i] = wheelDeg(i);
        }
        Arrays.fill(row, 11, 15, Double.NaN);
        if (hubMode) {
            row[11] = hub.getTurretTargetDeg();
            row[12] = hub.getTurretDeg(physics.turretAngleRad);
            if (turrets.length == 2) {
                row[13] = hub.getSecondTurretTargetDeg();
                row[14] = hub.getSecondTurretDeg(hardware.second.turretAngleRad);
            }
        } else {
            for (int i = 0; i < turrets.length; i++) {
                row[11 + 2 * i] = turrets[i].targetDeg;
                row[12 + 2 * i] = turrets[i].getAngleDeg();
            }
        }
        samples[sampleCount++ % kSampleCapacity] = row;
    }

    /** 程式要第 i 顆輪子轉到的角度 */
    private double targetDeg(int i) {
        SwerveModule module = module(i);
        if (module == null) return Double.NaN;
        boolean steering = hubMode ? module.getLastDrivePower() != 0.0 || module.getLastTurnPower() != 0.0
                : autoMode ? auto != null && !stoppedByUser && auto.isRunning()
                : Math.hypot(drive.vxMps, drive.vyMps)
                + Math.abs(drive.omegaRadPerSec) * DriveConstants.kDriveBaseRadiusMeters
                > ModuleConstants.kMinDriveSpeedMps;
        return steering ? Math.toDegrees(SwerveMath.angleWrapRad(module.getAngleRad() + module.getAngleErrorRad()))
                : Double.NaN;
    }

    /** 現在在控制第 i 顆輪子的程式 */
    private SwerveModule module(int i) {
        return hubMode ? hub.modules[i] : swerve.getModule(i);
    }

    /** 程式的第 i 顆輪子真正的角度 (deg) */
    private double wheelDeg(int i) {
        return Math.toDegrees(SwerveMath.angleWrapRad(physics.wheelAngleRad[hardware.wiredTo[i]]));
    }

    // =====================================================================
    // 4. 網頁指令
    // =====================================================================

    /** 執行一個指令 */
    private synchronized void command(String name, String text, int pod) {
        double value = text == null || text.isEmpty() ? 0.0 : Double.parseDouble(text);
        if (Double.isNaN(value) || Double.isInfinite(value)) throw new IllegalArgumentException("不是數字：" + text);
        // ! OpMode 裡的 ElapsedTime 用真實時間，模擬時間一變快、變慢、暫停，兩邊就對不上
        if (hubMode && (name.equals("step") || name.equals("playSpeed") || name.equals("pause") && value != 0)) {
            throw new IllegalArgumentException("Driver Hub 模式只能用真實時間跑");
        }
        switch (name) {
            // 4-1 時間
            case "pause": paused = value != 0; crash = ""; break;
            case "step": paused = true; cycle(); break;
            case "playSpeed": playSpeed = clamp(value, 0.05, 8.0); break;
            // 4-2 手動
            case "resetView": swerve.resetDriverForward(); drive.reset(); break;
            case "headingHold": drive.toggleHeadingHold(); break;
            case "fieldRelative": fieldRelative = !fieldRelative; drive.reset(); break;
            case "pathCorrection": pathCorrection = !pathCorrection; break;
            // 4-3 模式、路線
            case "auto": setHubMode(false); setAutoMode(value != 0); break;
            case "route": chooseRoute((int) value); break;
            case "start": startAuto(); break;
            case "stop": stoppedByUser = true; break;
            case "reset": resetPosition(); break;
            // 4-3-1 Driver Hub：v = 第幾個 OpMode
            case "hub": setHubMode(true); break;
            case "hubInit": setHubMode(true); hub.init((int) value); break;
            case "hubStart": hub.start(); break;
            case "hubStop": hub.stop(); break;
            // 4-4 干擾：1 = 往車子左邊推、-1 = 往右邊推
            case "push": push(value); break;
            case "block": block(); break;
            // 4-5 砲台示意
            case "aimPoints": twoPoints = value == 2; break;
            case "alliance": alliance = value == 1 ? Alliance.RED : Alliance.BLUE; break;
            // 4-6 故障、滑桿
            case "clearFaults": clearFaults(); break;
            default:
                if (name.startsWith("fault.")) setFault(name.substring(6), pod, value);
                else findSlider(name).set(value);
        }
    }

    /** 一支手把一段，用「;」隔開：leftX,leftY,rightX,rightY,LT,RT,按鍵 */
    private synchronized void setInput(String body) {
        String[] texts = body.trim().split(";");
        String[] parts = texts[0].split(",");
        if (parts.length < 3) return;
        for (int i = 0; i < pads.length; i++) setPad(pads[i], i < texts.length ? texts[i].split(",") : new String[0]);
        leftX = clamp(Double.parseDouble(parts[0]), -1, 1);
        leftY = clamp(Double.parseDouble(parts[1]), -1, 1);
        rightX = clamp(Double.parseDouble(parts[2]), -1, 1);
        lastInputNanos = System.nanoTime();
    }

    private static void setPad(Gamepad pad, String[] parts) {
        double[] v = new double[7];
        if (parts.length == v.length) Arrays.setAll(v, i -> Double.parseDouble(parts[i]));
        pad.left_stick_x = (float) clamp(v[0], -1, 1);
        pad.left_stick_y = (float) clamp(v[1], -1, 1);
        pad.right_stick_x = (float) clamp(v[2], -1, 1);
        pad.right_stick_y = (float) clamp(v[3], -1, 1);
        pad.left_trigger = (float) clamp(v[4], 0, 1);
        pad.right_trigger = (float) clamp(v[5], 0, 1);
        int buttons = (int) v[6];
        pad.a = (buttons & 1) != 0;
        pad.b = (buttons & 1 << 1) != 0;
        pad.x = (buttons & 1 << 2) != 0;
        pad.y = (buttons & 1 << 3) != 0;
        pad.left_bumper = (buttons & 1 << 4) != 0;
        pad.right_bumper = (buttons & 1 << 5) != 0;
        pad.back = (buttons & 1 << 8) != 0;
        pad.start = (buttons & 1 << 9) != 0;
        pad.left_stick_button = (buttons & 1 << 10) != 0;
        pad.right_stick_button = (buttons & 1 << 11) != 0;
        pad.dpad_up = (buttons & 1 << 12) != 0;
        pad.dpad_down = (buttons & 1 << 13) != 0;
        pad.dpad_left = (buttons & 1 << 14) != 0;
        pad.dpad_right = (buttons & 1 << 15) != 0;
        pad.guide = (buttons & 1 << 16) != 0;
    }

    /** 進出 Driver Hub：車子交給 OpMode 或交還給這裡的控制程式 */
    private void setHubMode(boolean on) {
        if (on == hubMode) return;
        if (hub.isActive()) throw new IllegalArgumentException("OpMode 還在跑，先按 STOP 再切換");
        if (on) {
            setAutoMode(false);
            paused = false;
            playSpeed = 1.0;
            swerve.stopModules();   // ! 交出去之前先停：模組會記住上次寫的功率，回來時才對得上
            hubMode = true;
            hub.resetPlace();
        } else {
            hubMode = false;
            swerve.setPodOffsetsMm(GyroConstants.kPinpointXPodOffsetMm, GyroConstants.kPinpointYPodOffsetMm);   // 測試 OpMode 會改掉
            resetPosition();
        }
    }

    private void setAutoMode(boolean on) {
        if (on == autoMode) return;
        autoMode = on;
        swerve.setVoltageCompensation(on
                ? DriveConstants.kAutoVoltageCompensation : DriveConstants.kTeleOpVoltageCompensation);
        swerve.setStartPushPower(on ? Double.NaN : OIConstants.kTeleMaxPushPower);
        resetPosition();
    }

    /** 選路線：畫出路徑、把車子放到起點，等「開始」 */
    private void chooseRoute(int index) {
        route = routes.get((int) clamp(index, 0, routes.size() - 1));
        if (autoMode) resetPosition();
    }

    private synchronized void useDrawnRoute(String text) {
        setHubMode(false);
        drawnText = text;
        chooseRoute(routes.size() - 1);
        setAutoMode(true);
    }

    private void resetPosition() {
        if (hubMode) {
            hub.resetPlace();
            return;
        }
        auto = null;
        pathError = "";
        pathXY = new double[0];
        pathVersion++;
        startPose = kTeleStart;
        if (autoMode) buildRoute(gains);
        place(startPose);
    }

    private void startAuto() {
        setAutoMode(true);
        AutoGains used = copy(gains);
        List<PathSegment> segments = buildRoute(used);
        if (segments.isEmpty()) return;
        place(startPose);
        auto = new AutoRun(swerve, physics, segments, used);
    }

    private List<PathSegment> buildRoute(AutoGains used) {
        pathError = "";
        List<PathSegment> segments = new ArrayList<>();
        try {
            PathBuilder builder = route.builder.apply(used);
            startPose = builder.getStartPose();
            segments = builder.build();
        } catch (RuntimeException e) {
            pathError = "路徑寫錯了：" + e.getMessage();
        }
        pathXY = PathSegment.outline(segments);
        pathVersion++;
        return segments;
    }

    private void place(Pose2d target) {
        physics.fieldMeters = isInsideField(target) ? DistanceUnit.INCH.toMeters(kFieldInches) : 0.0;
        pushUntilSec = blockUntilSec = 0.0;
        stoppedByUser = false;
        placeRobot(physics, hardware, swerve, target);
        drive.reset();
    }

    /** 把車子放到 target：先靜止幾圈讓感測器讀到新位置，再告訴程式「你在這裡」 */
    static void placeRobot(RobotPhysics physics, SimHardware hardware, SwerveSubsystem swerve, Pose2d target) {
        physics.place(target.getX(), target.getY(), target.getHeading());
        hardware.resync();
        for (int i = 0; i < 5; i++) {
            swerve.periodic();
            swerve.stopModules();
            hardware.advance(kLoopSec);
        }
        swerve.periodic();
        swerve.resetOdometry(target);
        physics.resetPeaks();
    }

    private boolean isInsideField(Pose2d start) {
        double field = DistanceUnit.INCH.toMeters(kFieldInches);
        double low = Math.min(DriveConstants.kRobotLengthMeters, DriveConstants.kRobotWidthMeters) / 2 - 0.02, high = field - low;   // 路線上每一點的朝向不知道，用比較窄的那一邊
        boolean inside = RobotPhysics.isInsideField(start.getX(), start.getY(), start.getHeading(), field);
        for (double value : pathXY) inside &= value > low && value < high;
        return inside;
    }

    private void push(double side) {
        pushX = -Math.sin(physics.headingRad) * kPushNewtons * side;
        pushY = Math.cos(physics.headingRad) * kPushNewtons * side;
        pushUntilSec = physics.tSec + kPushSec;
    }

    private void block() {
        blockX = physics.x;
        blockY = physics.y;
        blockUntilSec = physics.tSec + kBlockSec;
    }

    // =====================================================================
    // 5. 可調參數與故障
    // =====================================================================

    /** 網頁上所有滑桿 */
    private List<Slider> buildSliders() {
        List<Slider> list = new ArrayList<>();
        // 5-1 速度百分比
        list.add(new Slider("speed", "drivePercent", "平移速度", "%", OIConstants.kSpeedMinPercent, 100, 10,
                drive::getDriveSpeedPercent, v -> drive.changeDriveSpeedPercent(v - drive.getDriveSpeedPercent()),
                "kDriveSpeedStartPercent", ""));
        list.add(new Slider("speed", "turnPercent", "旋轉速度", "%", OIConstants.kSpeedMinPercent, 100, 10,
                drive::getTurnSpeedPercent, v -> drive.changeTurnSpeedPercent(v - drive.getTurnSpeedPercent()),
                "kTurnSpeedStartPercent", ""));

        // 5-2 轉向 P / D / F（四顆一起改）
        list.add(new Slider("turn", "turnP", "P", "", 0, 1, 0.005, () -> turnPidf().kP,
                v -> setTurnPidf(new PidfGains(v, turnPidf().kD, turnPidf().kF)),
                "PidfGains 的 P", "到位太慢 → 加；衝過頭 → 減"));
        list.add(new Slider("turn", "turnD", "D", "", 0, 0.05, 0.0005, () -> turnPidf().kD,
                v -> setTurnPidf(new PidfGains(turnPidf().kP, v, turnPidf().kF)),
                "PidfGains 的 D", "來回擺 → 加"));
        list.add(new Slider("turn", "turnF", "F", "", 0, 0.8, 0.01, () -> turnPidf().kF,
                v -> setTurnPidf(new PidfGains(turnPidf().kP, turnPidf().kD, v)),
                "PidfGains 的 F", "伺服剛好會動的功率：實車用斜坡測試量，不是用猜的"));

        // 5-3 自動 5 個
        list.add(new Slider("auto", "maxAccelMps2", "加速度", "m/s²", 0.5, 5, 0.1, () -> gains.maxAccelMps2,
                v -> gains.maxAccelMps2 = v, "kMaxAccelerationMetersPerSecondSquared", "起步打滑、翹頭 → 減"));
        list.add(new Slider("auto", "maxDecelMps2", "減速度", "m/s²", 0.5, 5, 0.1, () -> gains.maxDecelMps2,
                v -> gains.maxDecelMps2 = v, "kMaxDecelMetersPerSecondSquared", "衝過頭、煞車點頭 → 減"));
        list.add(new Slider("auto", "kPTranslation", "平移 kP", "", 1, 12, 0.5, () -> gains.kPTranslation,
                v -> gains.kPTranslation = v, "kPTranslation", "衝過頭 → 減；停不進 1 cm → 加"));
        list.add(new Slider("auto", "kPTheta", "朝向 kP", "", 1, 12, 0.5, () -> gains.kPTheta,
                v -> gains.kPTheta = v, "kPThetaController", "角度差太多 → 加；車頭來回晃 → 減"));
        list.add(new Slider("auto", "maxLateralAccelMps2", "彎道加速度", "m/s²", 0.5, 5, 0.1,
                () -> gains.maxLateralAccelMps2, v -> gains.maxLateralAccelMps2 = v,
                "kMaxLateralAccelMps2", "彎道往外滑 → 減"));

        // 5-4 物理假設
        list.add(new Slider("assume", "massKg", "車重", "kg", 6, 19, 0.5, () -> physics.massKg, v -> {
            physics.inertiaKgM2 *= v / physics.massKg;   // 車子變重，轉動也跟著變難
            physics.massKg = v;
        }, "", ""));
        list.add(new Slider("assume", "tireMu", "輪胎抓地力", "", 0.3, 1.3, 0.05, () -> physics.tireMu,
                v -> physics.tireMu = v, "", "越小越容易打滑"));
        list.add(new Slider("assume", "cgHeightMeters", "重心高度", "m", 0.05, 0.35, 0.01, () -> physics.cgHeightMeters,
                v -> physics.cgHeightMeters = v, "", "越高越容易翹起來，加速時四輪受力差越多"));
        list.add(new Slider("assume", "friction", "驅動摩擦", "功率", 0, 0.2, 0.01, () -> physics.driveFrictionPower, v -> {
            physics.driveFrictionPower = v;
            physics.driveStictionPower = v * 4.0 / 3.0;
        }, "", "車子剛好推得動的功率"));
        list.add(new Slider("assume", "servoBreakaway", "伺服起動功率", "功率", 0, 0.8, 0.01,
                () -> physics.servoBreakaway[0], v -> Arrays.fill(physics.servoBreakaway, v),
                "", "轉向伺服低於這個功率不會動"));
        list.add(new Slider("assume", "servoFullPower", "伺服全速功率", "功率", 0.1, 1, 0.01,
                () -> physics.servoFullPower[0], v -> Arrays.fill(physics.servoFullPower, v),
                "", "到這個功率就轉最快；輪子比實車慢就調小，比實車快就調大"));
        list.add(new Slider("assume", "batteryVolts", "電池電壓", "V", 9, 14, 0.1, () -> physics.batteryOpenVolts,
                v -> physics.batteryOpenVolts = v, "", "沒有出力時的電壓"));
        list.add(new Slider("assume", "loopMs", "控制迴圈", "ms", 5, 60, 1, () -> loopSec * 1000.0,
                v -> loopSec = v / 1000.0, "", "越慢反應越遲鈍"));

        // 5-5 砲台示意：雙點隔多遠、每座砲台的轉軸離車子中心多遠
        list.add(new Slider("target", "pairGap", "雙點間距", "in", 0, 10, 0.5, () -> pairGapInches, v -> pairGapInches = v,
                "kPairGapInches", "離截面積中心左右各一半；越大越靠近開口邊緣"));
        addOffsetSliders(list, "turret1", "turret", "", singleTurret[0]);
        addOffsetSliders(list, "turret2", "turretA", "A ", dualTurret[0]);
        addOffsetSliders(list, "turret2", "turretB", "B ", dualTurret[1]);
        return list;
    }

    /** 自動路徑網頁選 Pedro 時的參數 */
    private List<Slider> buildPedroSliders() {
        List<Slider> list = new ArrayList<>();
        list.add(new Slider("pedro", "pedroMaxSpeed", "最高車速", "in/s", 20, toInches(DriveConstants.kMaxAchievableSpeedMps), 1, () -> pedro.maxSpeedInPerSec,
                v -> pedro.maxSpeedInPerSec = v, "kMaxSpeedInPerSec", "照測試量到的填；目標比這個快時直接全功率加速，不是速度上限（每一段的速度在左邊調）"));
        list.add(new Slider("pedro", "pedroDecel", "自然減速度", "in/s²", 15, 150, 1, () -> pedro.naturalDecelInPerSec2,
                v -> pedro.naturalDecelInPerSec2 = v, "kNaturalDecelInPerSec2", "放掉油門後慢下來多快：衝過終點 → 減；太早慢下來 → 加"));
        list.add(new Slider("pedro", "pedroTranslationP", "平移 P", "/in", 0.02, 0.6, 0.01, () -> pedro.translationP,
                v -> pedro.translationP = v, "kTranslationP", "偏離路線拉不回來 → 加；左右晃 → 減"));
        list.add(new Slider("pedro", "pedroHeadingP", "朝向 P", "/rad", 0.5, 8, 0.1, () -> pedro.headingP,
                v -> pedro.headingP = v, "kHeadingP", "角度差太多 → 加；車頭來回晃 → 減"));
        list.add(new Slider("pedro", "pedroHeadingRatio", "車頭優先", "", 0, 1, 0.05, () -> pedro.headingDriveRatio,
                v -> pedro.headingDriveRatio = v, "kHeadingDriveRatio", "功率不夠分時：越大越先轉車頭，越小越先前進"));
        list.add(new Slider("pedro", "pedroTranslationTol", "偏多遠先修位置", "in", 0.5, 12, 0.5, () -> pedro.translationalToleranceIn,
                v -> pedro.translationalToleranceIn = v, "kTranslationalDeviationToleranceIn", "偏離超過這個就先修位置，再繼續前進"));
        list.add(new Slider("pedro", "pedroHeadingTol", "歪多少先修車頭", "°", 1, 90, 0.25, () -> pedro.headingToleranceDeg,
                v -> pedro.headingToleranceDeg = v, "kHeadingDeviationToleranceDeg", "歪超過這個就先修車頭，再繼續前進"));
        list.add(new Slider("pedro", "pedroBrakeAtEnd", "終點前主動煞車", "", 0, 1, 1, () -> pedro.brakeAtEnd ? 1 : 0,
                v -> pedro.brakeAtEnd = v >= 0.5, "kBrakeAtEnd", "關掉 = 只靠滑行停下來"));
        list.add(new Slider("pedro", "pedroCosineScale", "偏太多先停下修正", "", 0, 1, 1, () -> pedro.cosineScale ? 1 : 0,
                v -> pedro.cosineScale = v >= 0.5, "kCosineScale", "偏離超過容許值 2 倍時，先不前進"));
        return list;
    }

    private static void addOffsetSliders(List<Slider> list, String group, String key, String name, TurretRig turret) {
        list.add(new Slider(group, key + "X", name + "前後", "in", -6, 6, 0.5, () -> turret.xInches, v -> turret.xInches = v, "", ""));
        list.add(new Slider(group, key + "Y", name + "左右", "in", -6, 6, 0.5, () -> turret.yInches, v -> turret.yInches = v, "", ""));
    }

    private Slider findSlider(String key) {
        for (List<Slider> list : Arrays.asList(sliders, pedroSliders)) {
            for (Slider slider : list) if (slider.key.equals(key)) return slider;
        }
        throw new IllegalArgumentException("沒有這個指令：" + key);
    }

    private PidfGains turnPidf() {
        return swerve.getModule(0).getTurnPidf();
    }

    private void setTurnPidf(PidfGains pidf) {
        for (int i = 0; i < 4; i++) swerve.getModule(i).setTurnPidf(pidf);
    }

    private static AutoGains copy(AutoGains from) {
        AutoGains to = AutoGains.defaults();
        to.maxAccelMps2 = from.maxAccelMps2;
        to.maxDecelMps2 = from.maxDecelMps2;
        to.kPTranslation = from.kPTranslation;
        to.kPTheta = from.kPTheta;
        to.maxLateralAccelMps2 = from.maxLateralAccelMps2;
        return to;
    }

    private void setFault(String key, int pod, double value) {
        double[] values = faults.get(key);
        if (values == null) throw new IllegalArgumentException("沒有這個故障：" + key);
        values[Math.min(pod, values.length - 1)] = value;
        applyFaults();
    }

    private void clearFaults() {
        for (double[] values : faults.values()) Arrays.fill(values, 0.0);
        applyFaults();
    }

    /** 把 faults 表交給假硬體 */
    private void applyFaults() {
        for (int i = 0; i < 4; i++) {
            hardware.driveWiredBackwards[i] = faults.get("driveReversed")[i] != 0;
            hardware.servoWiredBackwards[i] = faults.get("servoReversed")[i] != 0;
            hardware.offsetErrorDeg[i] = faults.get("offsetDeg")[i];
            hardware.encoderDead[i] = faults.get("encoderDead")[i] != 0;
            physics.servoJammed[i] = faults.get("jammed")[i] != 0;
            physics.driveStrength[i] = faults.get("weak")[i] != 0 ? 0.4 : 1.0;
        }
        boolean swapped = faults.get("swapped")[0] != 0;   // FL 與 FR 的名稱填反
        hardware.wiredTo[0] = swapped ? 1 : 0;
        hardware.wiredTo[1] = swapped ? 0 : 1;
        hardware.pinpointDead = faults.get("pinpointDead")[0] != 0;
        hardware.podsUnplugged = faults.get("podsUnplugged")[0] != 0;
        hardware.xPodReversed = faults.get("xPodReversed")[0] != 0;
        hardware.yPodReversed = faults.get("yPodReversed")[0] != 0;
    }

    // =====================================================================
    // 6. 測試路線（場地座標：in / deg；PhysicsCheck 也跑同一份）
    // =====================================================================

    static final List<Route> kRoutes = Arrays.asList(
            new Route("line24", "直線 61 cm", g -> new PathBuilder(24, 16, 0, g).line(48, 16)),
            new Route("line60", "直線 152 cm", g -> new PathBuilder(24, 16, 0, g).line(84, 16).speed(1.5)),
            new Route("turn90", "原地轉 90°", g -> new PathBuilder(24, 24, 0, g).turn(90)),
            new Route("line24x180", "直線 61 cm，邊走邊轉 180°", g -> new PathBuilder(24, 16, 0, g).line(48, 16, 180)),
            new Route("scurve", "S 曲線（貝茲）", g -> new PathBuilder(24, 12, 0, g)
                    .curve(new double[][]{{60, 12}, {24, 36}}, 60, 36).speed(1.2)),
            new Route("zigzag", "折線，不停車", g -> new PathBuilder(24, 16, 0, g)
                    .line(36, 28).passThrough().line(48, 16).passThrough().line(60, 28).passThrough().line(72, 16)),
            new Route("jumps", "連續大跳：前 → 左 → 後 → 右", g -> new PathBuilder(24, 16, 0, g)
                    .line(48, 16).line(48, 40).line(24, 40).line(24, 16)),
            new Route("jumpsPass", "連續大跳，圓角不停車", g -> new PathBuilder(24, 16, 0, g)
                    .line(48, 16).passThrough().line(48, 40).passThrough()
                    .line(24, 40).passThrough().line(24, 16)),
            new Route("spline", "平滑曲線，車頭朝前進方向", g -> new PathBuilder(16, 20, 0, g)
                    .spline(new double[][]{{40, 20}, {64, 32}}, 88, 32).tangent()),
            new Route("arc", "圓弧，車頭一直看著圓心", g -> new PathBuilder(24, 16, 0, g)
                    .arc(42, 34, 60, 16).facePoint(42, 16)),
            new Route("reverse", "倒車曲線，再橫移（途中轉 90°）", g -> new PathBuilder(72, 16, 0, g)
                    .curve(new double[][]{{48, 16}}, 36, 34).tangentReversed()
                    .line(84, 34).headingAt(new double[][]{{0.25, -56}, {0.75, 34}})),
            new Route("backForth", "前進再直接後退（折返不停穩）", g -> new PathBuilder(24, 16, 0, g)
                    .line(60, 16).passThrough().line(24, 16)),
            new Route("turnMidway", "直線 122 cm，走到 20% ~ 60% 時轉 90°", g -> new PathBuilder(24, 16, 0, g)
                    .line(72, 16).headingAt(new double[][]{{0.2, 0}, {0.6, 90}})),
            new Route("lap", "繞一圈回到原點，再原地轉 90°", g -> new PathBuilder(24, 16, 0, g)
                    .line(48, 16).passThrough().line(48, 40).passThrough()
                    .line(24, 40).passThrough().line(24, 16).passThrough().turn(90)));

    /** 「畫路線」文字裡，哪些開頭代表新的一段 */
    private static final List<String> kShapeWords = Arrays.asList("line", "curve", "spline", "arc", "turn");

    /** 「畫路線」網頁送來的文字 → PathBuilder */
    static PathBuilder drawnRoute(String text, AutoGains gains) {
        if (text.trim().isEmpty()) throw new IllegalArgumentException("還沒有畫路線，請先按「畫路線」");
        PathBuilder builder = null;
        for (String line : text.trim().split("\\R")) {
            String[] words = line.trim().split(" ");
            double[] v = Arrays.stream(words).skip(1).mapToDouble(Double::parseDouble).toArray();
            int end = v.length - 2;   // 最後兩個數字是終點 x、y
            switch (words[0]) {
                case "start": builder = new PathBuilder(v[0], v[1], v[2], gains); break;
                case "line": builder.line(v[0], v[1]); break;
                case "curve": builder.curve(pairs(v, end), v[end], v[end + 1]); break;
                case "spline": builder.spline(pairs(v, end), v[end], v[end + 1]); break;
                case "arc": builder.arc(v[0], v[1], v[2], v[3]); break;
                case "turn": builder.turn(v[0]); break;
                case "heading": builder.heading(v[0]); break;
                case "headingAt": builder.headingAt(pairs(v, v.length)); break;
                case "tangent": builder.tangent(); break;
                case "tangentReversed": builder.tangentReversed(); break;
                case "facePoint": builder.facePoint(v[0], v[1]); break;
                case "speed": builder.speed(v[0]); break;
                case "passThrough": if (v.length > 0) builder.passThrough(v[0]); else builder.passThrough(); break;
                case "then": builder.then(new PathSegment.Action("動作", v[0], () -> { })); break;
                default: throw new IllegalArgumentException("看不懂：" + line);
            }
        }
        return builder;
    }

    /** 前 count 個數字兩兩一組 */
    private static double[][] pairs(double[] values, int count) {
        double[][] result = new double[count / 2][];
        for (int i = 0; i < result.length; i++) result[i] = new double[]{values[2 * i], values[2 * i + 1]};
        return result;
    }

    static Pose2d pose(double xInches, double yInches, double headingDeg) {
        return new Pose2d(DistanceUnit.INCH.toMeters(xInches), DistanceUnit.INCH.toMeters(yInches),
                Math.toRadians(headingDeg));
    }

    // =====================================================================
    // 7. HTTP
    // =====================================================================

    private void startServer(Path webDir, int port) throws IOException {
        HttpServer server = HttpServer.create(new InetSocketAddress("127.0.0.1", port), 0);
        // 7-1 網頁、場地圖、兩頁共用的車子畫法、開機動畫
        server.createContext("/", ex -> send(ex, 200, "text/html; charset=utf-8",
                Files.readAllBytes(webDir.resolve("index.html"))));
        server.createContext("/field.png", ex -> send(ex, 200, "image/png",
                Files.readAllBytes(webDir.resolve("field.png"))));
        server.createContext("/path", ex -> send(ex, 200, "text/html; charset=utf-8",
                Files.readAllBytes(webDir.resolve("path.html"))));
        server.createContext("/car.js", ex -> send(ex, 200, "text/javascript; charset=utf-8",
                Files.readAllBytes(webDir.resolve("car.js"))));
        server.createContext("/boot.js", ex -> send(ex, 200, "text/javascript; charset=utf-8",
                Files.readAllBytes(webDir.resolve("boot.js"))));
        server.createContext("/boot.bin.gz", ex -> send(ex, 200, "application/octet-stream",
                Files.readAllBytes(webDir.resolve("boot.bin.gz"))));
        // 7-2 開網頁時抓一次：滑桿、路線、尺寸
        handle(server, "/api/info", (query, body) -> infoJson());
        // 7-3 每 33 ms：送手把（格式見 setInput），拿回狀態與 since 之後的圖表資料
        handle(server, "/api/tick", (query, body) -> {
            setInput(body);
            return stateJson(Double.parseDouble(query.getOrDefault("since", "0")));
        });
        // 7-4 指令：/api/set?k=名稱&v=數字&i=第幾顆輪子
        handle(server, "/api/set", (query, body) -> {
            command(query.getOrDefault("k", ""), query.get("v"),
                    (int) clamp(Double.parseDouble(query.getOrDefault("i", "0")), 0, 3));
            return "{\"ok\":true}";
        });
        // 7-4-0 即時調整：/api/live?k=名稱&v=值
        handle(server, "/api/live", (query, body) -> live(query.get("k"), query.get("v")));
        // 7-4-1 Swerve_Tuner：啟動中心問要不要改接這台車，還有「替我推」按鈕
        handle(server, "/api/tuner", (query, body) -> "{\"on\":" + hub.isTunerOnline() + "}");
        server.createContext("/push", ex -> {
            hub.hand.accept(ex.getRequestURI().getQuery());
            ex.sendResponseHeaders(204, -1);
            ex.close();
        });
        // 7-5 路徑：pathVersion 變了才抓
        handle(server, "/api/path", (query, body) -> pathJson());
        // 7-6 畫路線：preview 只算給網頁看
        handle(server, "/api/preview", (query, body) -> isPedro(query) ? pedroPreviewJson(body) : previewJson(body));
        handle(server, "/api/animate", (query, body) -> animateJson(body, isPedro(query)));
        handle(server, "/api/drawn", (query, body) -> {
            useDrawnRoute(body);
            return "{\"ok\":true}";
        });
        // 7-7 把拉過的滑桿寫進常數檔：/api/constants?group=turn、auto（Constants）、pedro或 target
        // ! 會改檔案，只收這個網頁自己送的 POST（別的網站也能對 localhost 送要求）
        Path teamcode = webDir.resolve("../../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode").normalize();
        server.createContext("/api/constants", ex -> {
            boolean mine = isFromThisPage(ex, port);
            int status = mine ? 200 : 403;
            String text = "{\"ok\":false,\"error\":\"只能從模擬器的網頁使用\"}";
            if (mine) {
                try {
                    Map<String, String> query = parseQuery(ex.getRequestURI().getRawQuery());
                    String group = query.getOrDefault("group", "");
                    if (group.equals("live")) {
                        List<ConstantsWriter.Edit> edits = ConstantsWriter.parse(new String(ex.getRequestBody().readAllBytes(), StandardCharsets.UTF_8));
                        text = ConstantsWriter.reply(teamcode, edits, query.containsKey("check"), RobotConfig.current.name);
                    } else {
                        text = writeConstants(teamcode, group);
                    }
                } catch (IOException | IllegalArgumentException | JSONException e) {
                    status = 400;
                    text = new Json().put("ok", false).put("error", "沒有寫入：" + e.getMessage()).toString();
                }
            }
            send(ex, status, "application/json; charset=utf-8", text.getBytes(StandardCharsets.UTF_8));
        });
        // 7-8 單獨開模擬器時，按「真的機器」才打開啟動中心
        server.createContext("/api/hub", ex -> {
            boolean mine = isFromThisPage(ex, port);
            if (mine) startHub(webDir);
            send(ex, mine ? 200 : 403, "application/json; charset=utf-8", ("{\"ok\":" + mine + "}").getBytes(StandardCharsets.UTF_8));
        });
        // 7-8-1 換一台車：跟車上的 Swerve_選車 一樣，存檔後整個模擬器重開
        server.createContext("/api/robot", ex -> {
            String problem = isFromThisPage(ex, port) ? chooseRobot(parseQuery(ex.getRequestURI().getRawQuery()).get("name")) : "只能從模擬器的網頁使用";
            send(ex, problem == null ? 200 : 400, "application/json; charset=utf-8",
                    new Json().put("ok", problem == null).put("error", problem == null ? "" : problem).toString().getBytes(StandardCharsets.UTF_8));
        });
        // 7-9 問 AI：要想十幾秒，另外開執行緒，不能擋住 7-3
        server.createContext("/api/ask", ex -> {
            if (!isFromThisPage(ex, port)) {
                send(ex, 403, "text/plain; charset=utf-8", new byte[0]);
                return;
            }
            Thread asking = new Thread(() -> {
                try (ex) {
                    Hub.ask(ex);
                } catch (IOException | JSONException e) {
                    // 網頁關掉或又問了新的
                }
            });
            asking.setDaemon(true);
            asking.start();
        });
        server.start();
    }

    /** null = 換好了，馬上重開 */
    private synchronized String chooseRobot(String name) {
        if (hubMode && hub.isActive()) return "OpMode 還在跑，先按 STOP 再換車";
        if (Arrays.stream(RobotConfig.kRobots).noneMatch(robot -> robot.name.equals(name))) return "沒有這台車：" + name;
        try {
            RobotConfig.saveSelection(name);
        } catch (IOException e) {
            return "存不進去：" + e.getMessage();
        }
        AppUtil.getInstance().restartApp(0);
        return null;
    }

    /** true = 模擬器自己的網頁送的 POST；別的網站也能對 localhost 送要求 */
    private static boolean isFromThisPage(HttpExchange ex, int port) {
        String host = ex.getRequestHeaders().getFirst("Host"), origin = ex.getRequestHeaders().getFirst("Origin");
        return ex.getRequestMethod().equals("POST") && ("http://" + host).equals(origin)
                && (host.equals("localhost:" + port) || host.equals("127.0.0.1:" + port));
    }

    /** 用同一份編譯結果打開啟動中心，不用重新編譯；模擬器關掉時一起關 */
    private static synchronized void startHub(Path webDir) throws IOException {
        if (hubProcess != null && hubProcess.isAlive()) return;
        hubProcess = new ProcessBuilder(Paths.get(System.getProperty("java.home"), "bin", "java").toString(), "-Dstdout.encoding=UTF-8", "-Dstderr.encoding=UTF-8",
                "-Dsim.data=" + System.getProperty("sim.data", ""), "-cp", System.getProperty("java.class.path"),
                "desktopsim.Hub", System.getProperty("sim.assets"), webDir.toString(), "--quiet").inheritIO().start();
        Process started = hubProcess;
        // ! 強制結束啟動中心時它來不及關自己開的程式，所以連底下的一起關
        Runtime.getRuntime().addShutdownHook(new Thread(() -> {
            started.descendants().forEach(ProcessHandle::destroy);
            started.destroy();
        }));
    }

    private synchronized String writeConstants(Path teamcode, String group) throws IOException {
        List<Slider> changed = new ArrayList<>();
        List<ConstantsWriter.Edit> edits = new ArrayList<>();
        for (Slider slider : group.equals("pedro") ? pedroSliders : sliders) {
            if (slider.group.equals(group) && !(Math.abs(slider.getter.getAsDouble() - slider.savedValue) <= slider.step / 10)) changed.add(slider);   // ! NaN（還沒填）也算改過
        }
        if (!changed.isEmpty() && group.equals("turn")) {
            PidfGains now = turnPidf();
            String value = "new PidfGains(" + number(now.kP) + ", " + number(now.kD) + ", " + number(now.kF) + ")";
            for (String pod : new String[]{"kFrontLeftPod", "kFrontRightPod", "kBackLeftPod", "kBackRightPod"}) {
                edits.add(new ConstantsWriter.Edit("Swerve/Constants.java", "DriveConstants", pod, value));
            }
        } else if (group.equals("auto")) {
            for (Slider slider : changed) {
                edits.add(new ConstantsWriter.Edit("Swerve/Constants.java", "AutoConstants", slider.constantName, number(slider.getter.getAsDouble())));
            }
        } else if (!changed.isEmpty() && group.equals("target")) {
            edits.add(new ConstantsWriter.Edit("subsystem/SubsystemConstants.java", "AimConstants", "kPairGapInches", number(pairGapInches)));
        } else if (group.equals("pedro")) {
            for (Slider slider : changed) {
                double value = slider.getter.getAsDouble();
                edits.add(new ConstantsWriter.Edit("Swerve/pedro/PedroConstants.java", "pedro", slider.constantName,
                        slider.isSwitch() ? String.valueOf(value != 0) : number(value)));
            }
        }
        List<String> changes = ConstantsWriter.write(teamcode, edits, RobotConfig.current.name);
        for (Slider slider : changed) slider.savedValue = slider.getter.getAsDouble();
        return new Json().put("ok", true).put("changes", changes).toString();
    }

    /** 最多 4 位小數，不留尾端的 0 */
    static String number(double value) {
        return BigDecimal.valueOf(value).setScale(4, RoundingMode.HALF_UP).stripTrailingZeros().toPlainString();
    }

    private interface Handler {
        String handle(Map<String, String> query, String body);
    }

    private static void handle(HttpServer server, String path, Handler handler) {
        server.createContext(path, ex -> {
            int status = 200;
            String text;
            try {
                String body = new String(ex.getRequestBody().readAllBytes(), StandardCharsets.UTF_8);
                text = handler.handle(parseQuery(ex.getRequestURI().getRawQuery()), body);
            } catch (RuntimeException e) {
                status = 400;
                text = new Json().put("ok", false).put("error", String.valueOf(e.getMessage())).toString();
            }
            send(ex, status, "application/json; charset=utf-8", text.getBytes(StandardCharsets.UTF_8));
        });
    }

    private static void send(HttpExchange ex, int status, String type, byte[] data) throws IOException {
        ex.getResponseHeaders().set("Content-Type", type);
        ex.getResponseHeaders().set("Cache-Control", "no-store");
        ex.sendResponseHeaders(status, data.length);
        ex.getResponseBody().write(data);
        ex.close();
    }

    private static Map<String, String> parseQuery(String query) {
        Map<String, String> map = new HashMap<>();
        if (query == null) return map;
        for (String part : query.split("&")) {
            int equals = part.indexOf('=');
            if (equals > 0) map.put(part.substring(0, equals), part.substring(equals + 1));
        }
        return map;
    }

    // =====================================================================
    // 8. 送給網頁的資料
    // =====================================================================

    private synchronized String infoJson() {
        List<Json> sliderList = new ArrayList<>(), routeList = new ArrayList<>(), tune = new ArrayList<>();
        for (Slider slider : sliders) sliderList.add(slider.toJson());
        for (Slider slider : sliders) if (slider.group.equals("auto")) tune.add(slider.toJson().put("value", slider.getter.getAsDouble()));
        for (Slider slider : pedroSliders) tune.add(slider.toJson().put("value", slider.getter.getAsDouble()));
        for (Route r : routes) routeList.add(new Json().put("id", r.id).put("label", r.label));
        List<Json> opModes = new ArrayList<>();
        for (DriverHub.Entry e : hub.entries) opModes.add(new Json().put("name", e.name).put("group", e.group).put("auto", e.autonomous));
        List<String> robots = new ArrayList<>();
        for (RobotConfig robot : RobotConfig.kRobots) robots.add(robot.name);
        return new Json().put("robot", RobotConfig.current.name).put("robots", robots).put("boot", kBootId).put("sliders", sliderList).put("routes", routeList).put("opModes", opModes).put("tune", tune)
                .put("hubUrl", System.getProperty("sim.hubUrl", ""))   // 啟動中心
                .put("fieldIn", kFieldInches)
                .put("wheelBaseIn", toInches(DriveConstants.kWheelBaseMeters))
                .put("trackIn", toInches(DriveConstants.kTrackWidthMeters))
                .put("robotLengthIn", toInches(DriveConstants.kRobotLengthMeters))
                .put("robotWidthIn", toInches(DriveConstants.kRobotWidthMeters))
                .put("turretEndDeg", TurretConstants.kType == TurretConstants.Type.CR ? TurretRig.endDeg(TurretConstants.kMain) : Double.NaN)   // null = 沒有轉不到的地方
                .put("turretReadyDeg", TurretConstants.kReadyToleranceDeg)
                .put("turrets", Arrays.stream(turretConfigs).map(config -> new double[]{config.offsetXInches, config.offsetYInches}).collect(Collectors.toList()))
                .put("pairGapIn", twoPoints ? pairGapInches : 0.0)
                .put("aimLineHalfIn", AimConstants.kLineHalfInches).put("ballIn", AimConstants.kBallInches)
                .put("opening", Arrays.asList(AimConstants.kOpeningInches))
                .put("goals", Arrays.asList(AimTarget.openingInHalf(alliance, -1), AimTarget.openingInHalf(alliance, 1)))
                .put("maxMps", DriveConstants.kPhysicalMaxSpeedMetersPerSecond)
                .put("topMps", AutoConstants.kTopSpeedMps)
                .put("defaultMps", AutoConstants.kDefaultSegmentSpeedMps).toString();
    }

    private synchronized String pathJson() {
        double[] shown = hubMode ? hub.pathXY : pathXY;
        double[] inches = new double[shown.length];
        for (int i = 0; i < inches.length; i++) inches[i] = toInches(shown[i]);
        return new Json().put("version", shownPathVersion()).put("xy", inches).toString();
    }

    /** 兩邊各自數，加起來：不管哪一邊換路線都會變 */
    private int shownPathVersion() {
        return pathVersion + hub.pathVersion;
    }

    /** 用車上同一份 PathBuilder 算出來的路線 */
    private synchronized String previewJson(String text) {
        PathBuilder builder = drawnRoute(text, gains);
        Json reply = new Json().put("shapes", shapePoints(text, gains)).put("heads", endHeadingsDeg(text, gains));
        double headingRad = builder.getStartPose().getHeading();
        List<Json> list = new ArrayList<>();
        List<PathSegment> segments;
        try {
            segments = builder.build();
        } catch (RuntimeException e) {
            return reply.put("ok", false).put("error", String.valueOf(e.getMessage())).toString();
        }
        for (PathSegment segment : segments) {
            list.add(new Json().put("label", segment.label).put("sec", PathFollower.plannedSec(segment, headingRad, gains))
                    .put("points", samplePoints(segment.path)));
            headingRad = segment.targetPose.getHeading();
        }
        return reply.put("ok", true).put("segments", list).toString();
    }

    private static boolean isPedro(Map<String, String> query) {
        return "pedro".equals(query.get("engine"));
    }

    /** 同一條路線換成 Pedro：形狀、車頭都是 Pedro 自己算的 */
    private synchronized String pedroPreviewJson(String text) {
        checkHubIdle();
        Json reply = new Json();
        try {
            PedroRoute route = PedroRoute.withParams(pedro, algorithm -> new PedroRoute(text));
            List<Json> list = new ArrayList<>(), steps = new ArrayList<>();
            for (PedroRoute.Step step : route.steps) {
                list.add(new Json().put("points", step.points));
                steps.add(new Json().put("code", step.code).put("piece", step.lastPiece));
            }
            return reply.put("ok", true).put("shapes", route.shapes).put("heads", route.headsDeg)
                    .put("segments", list).put("steps", steps).toString();
        } catch (RuntimeException e) {
            return reply.put("ok", false).put("error", String.valueOf(e.getMessage()))
                    .put("shapes", shapePoints(text, gains)).put("heads", endHeadingsDeg(text, gains)).toString();
        }
    }

    /** ! 控制程式的時鐘、Pedro 的設定全程式只有一份：OpMode 在跑時不能借用 */
    private void checkHubIdle() {
        if (hubMode && hub.isActive()) throw new IllegalArgumentException("模擬器正在跑 OpMode，請先按 STOP");
    }

    // ! 要鎖住，模擬器的車子才不會同時在跑
    private synchronized String animateJson(String text, boolean isPedro) {
        checkHubIdle();
        List<double[]> points = new ArrayList<>();
        boolean done;
        double lateralCm = 0, errorCm = 0, errorDeg = 0;   // 都取最差的那一段
        if (isPedro) {
            PedroRoute.Run run = PedroRoute.withParams(pedro, algorithm ->
                    new PedroRoute(text).drive(algorithm, alliance, filmTurrets(), kLoopSec, kAnimateLoops, kAnimateMaxSec));
            points = run.points;
            done = run.finished && run.timeouts == 0;
            lateralCm = run.lateralCm;
            errorCm = run.errorCm;
            errorDeg = run.errorDeg;
        } else {
            AutoRun run = driveDrawn(text, points, gains, alliance, filmTurrets());
            done = run.state == AutoRun.State.DONE;
            for (SegmentResult result : run.results) {
                if (result.command.getFollower().getResult() == PathFollower.Result.SEGMENT_TIMEOUT) done = false;
                lateralCm = Math.max(lateralCm, result.lateralCm);
                errorCm = Math.max(errorCm, result.errorCm);
                errorDeg = Math.max(errorDeg, Math.abs(result.errorDeg));
            }
        }
        return new Json().put("ok", true).put("done", done)
                .put("lateralCm", lateralCm).put("errorCm", errorCm).put("errorDeg", errorDeg)
                .put("stepSec", kAnimateLoops * kLoopSec).put("points", points).toString();
    }

    /** 另外拿一台車把畫的路線跑完，不會動到畫面上那台 */
    static AutoRun driveDrawn(String text, List<double[]> points, AutoGains gains, Alliance alliance) {
        return driveDrawn(text, points, gains, alliance, TurretRig::forSingleFilm);
    }

    /** 動畫的砲台：幾座跟著車，單點／雙點跟畫面上一樣 */
    private Function<AimTarget, TurretRig[]> filmTurrets() {
        boolean dual = turrets.length == 2, two = twoPoints;
        double gap = pairGapInches;
        return aim -> TurretRig.forFilm(aim, dual, two, gap);
    }

    private static AutoRun driveDrawn(String text, List<double[]> points, AutoGains gains, Alliance alliance,
                                      Function<AimTarget, TurretRig[]> rigs) {
        PathBuilder builder = drawnRoute(text, gains);
        List<PathSegment> segments = builder.build();
        LongSupplier clock = SwerveModule.nanoClock;
        try {
            RobotPhysics physics = new RobotPhysics();
            SimHardware hardware = new SimHardware(physics, 1);
            SwerveSubsystem swerve = new SwerveSubsystem(hardware);
            swerve.setVoltageCompensation(DriveConstants.kAutoVoltageCompensation);
            placeRobot(physics, hardware, swerve, builder.getStartPose());
            AutoRun run = new AutoRun(swerve, physics, segments, gains);
            TurretRig[] film = rigs.apply(new AimTarget(swerve, alliance));
            for (TurretRig turret : film) turret.step(kLoopSec);   // 先算一次，第一點才有瞄準結果
            for (int loop = 0; ; loop++) {
                boolean last = !run.isRunning() || run.elapsedSec > kAnimateMaxSec;
                if (last || loop % kAnimateLoops == 0) {
                    points.add(filmRow(physics, film));
                }
                if (last) return run;
                swerve.periodic();
                run.step(kLoopSec);
                for (TurretRig turret : film) turret.step(kLoopSec);
                hardware.advance(kLoopSec);
            }
        } finally {
            SwerveModule.nanoClock = clock;
        }
    }

    /** 動畫的一點：x、y (in)、車頭 (deg)、車速 (m/s)，四顆輪子各「方向 (deg)、輪速 (m/s)」（FL、FR、BL、BR），砲台：轉軸 x、y (in)、角度 (deg)、還差幾度、離瞄準點 (cm)、球會被車速帶走多遠 x、y (in)、瞄準點 x、y (in)；雙砲台時第二座再接同樣 9 個 */
    static double[] filmRow(RobotPhysics physics, TurretRig... turrets) {
        double[] row = new double[12 + 9 * turrets.length];
        row[0] = toInches(physics.x);
        row[1] = toInches(physics.y);
        row[2] = Math.toDegrees(physics.headingRad);
        row[3] = Math.hypot(physics.vx, physics.vy);
        for (int i = 0; i < 4; i++) {
            row[4 + 2 * i] = Math.toDegrees(physics.wheelAngleRad[i]);
            row[5 + 2 * i] = physics.wheelMps[i];
        }
        for (int i = 0; i < turrets.length; i++) System.arraycopy(turrets[i].filmValues(), 0, row, 12 + 9 * i, 9);
        return row;
    }

    /** 每 5 cm 一點：x、y (in)、車頭 (deg)、速度上限 (m/s) */
    private static List<double[]> samplePoints(SampledPath path) {
        int count = Math.max(1, (int) Math.ceil(path.getLengthMeters() / 0.05));
        List<double[]> points = new ArrayList<>();
        for (int i = 0; i <= count; i++) {
            double progress = path.getLengthMeters() * i / count;
            points.add(new double[]{toInches(path.getX(progress)), toInches(path.getY(progress)),
                    Math.toDegrees(path.getHeadingRad(progress)), path.getMaxSpeedMps(progress)});
        }
        return points;
    }

    /** 畫的每一段走完時車頭朝哪 (deg，-180 ~ 180) */
    static List<Double> endHeadingsDeg(String text, AutoGains gains) {
        List<Double> headings = new ArrayList<>();
        String[] lines = text.trim().split("\\R");
        for (int end = 2; end <= lines.length; end++) {
            if (end < lines.length && !kShapeWords.contains(lines[end].trim().split(" ")[0])) continue;
            try {
                List<PathSegment> segments = drawnRoute(String.join("\n", Arrays.copyOf(lines, end)), gains).build();
                headings.add(Math.toDegrees(segments.get(segments.size() - 1).targetPose.getHeading()));
            } catch (RuntimeException e) {
                break;
            }
        }
        return headings;
    }

    /** 畫的每一段各自的點 */
    static List<List<double[]>> shapePoints(String text, AutoGains gains) {
        List<List<double[]>> shapes = new ArrayList<>();
        String from = "";   // 這一段的起點「x y」
        for (String line : text.trim().split("\\R")) {
            String[] words = line.trim().split(" ");
            switch (words[0]) {
                case "start": from = words[1] + " " + words[2]; break;
                case "turn": shapes.add(new ArrayList<>()); break;
                case "line": case "curve": case "spline": case "arc":
                    shapes.add(samplePoints(drawnRoute("start " + from + " 0\n" + line, gains).build().get(0).path));
                    from = words[words.length - 2] + " " + words[words.length - 1];
                    break;
                default:   // 朝向、速度、動作不影響形狀
            }
        }
        return shapes;
    }

    private synchronized String stateJson(double sinceSec) {
        // 8-1 車子真正的位置，以及程式從 Pinpoint 讀到的位置（seen）
        SwerveSubsystem base = hubMode ? hub.swerve : swerve;   // null = OpMode 沒用 SwerveSubsystem（Pedro、測試）
        Pose2d seen = hubMode ? hub.getSeenPose() : swerve.getPose();
        StringBuilder stalled = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            if (module(i) != null && module(i).isTurnStalled()) stalled.append(module(i).getName()).append(' ');
        }
        double slipMps = 0.0;
        for (double slip : physics.wheelSlipMps) slipMps = Math.max(slipMps, slip);
        // * 模擬一步 12 ms、畫面 16.6 ms，直接畫會一格走 1 步、一格走 2 步而頓挫：把還沒模擬的零頭補進畫面位置
        double aheadSec = paused ? 0.0 : Math.min(owedSec + (System.nanoTime() - caughtUpNanos) / 1e9 * playSpeed, loopSec);
        // * seen 是這一圈開頭讀的（舊了一圈多）：畫面上用回報速度補到同一個時刻，只影響顯示
        double seenAgeSec = loopSec + Math.min(hardware.pinpointLagSec, loopSec * 0.4) + aheadSec;
        double[] seenVel = hardware.getPinpointVelocity();
        Json robot = new Json()
                .put("x", toInches(physics.x + physics.vx * aheadSec)).put("y", toInches(physics.y + physics.vy * aheadSec))
                .put("deg", Math.toDegrees(SwerveMath.angleWrapRad(physics.headingRad + physics.omega * aheadSec)))
                .put("seenX", toInches(seen.getX() + seenVel[0] * seenAgeSec))
                .put("seenY", toInches(seen.getY() + seenVel[1] * seenAgeSec))
                .put("seenDeg", Math.toDegrees(SwerveMath.angleWrapRad(seen.getHeading() + seenVel[2] * seenAgeSec)))
                .put("mps", Math.hypot(physics.vx, physics.vy)).put("degPerSec", Math.toDegrees(physics.omega))
                .put("accel", physics.accelMps2).put("tipLimit", physics.tipLimitMps2())
                .put("volts", physics.batteryVolts).put("amps", physics.batteryAmps).put("slip", slipMps)
                .put("poseLost", hubMode ? !hardware.getPinpointStatus().equals("READY") : swerve.isPoseLost())
                .put("poseBroken", isPoseBroken())
                .put("stalled", stalled.toString().trim())
                .put("pinpoint", hardware.getPinpointStatus())
                .put("driveScale", base == null ? Double.NaN : base.getLastDriveScale());

        // 8-2 四顆輪子
        List<Json> wheels = new ArrayList<>();
        for (int i = 0; i < 4; i++) {
            int wheel = hardware.wiredTo[i];
            SwerveModule module = module(i);
            wheels.add(new Json().put("name", DriveConstants.kAllPods[i].podName).put("pos", wheel)
                    .put("deg", wheelDeg(i)).put("readDeg", module == null ? Double.NaN : Math.toDegrees(module.getAngleRad()))
                    .put("targetDeg", targetDeg(i))
                    .put("drive", hardware.getDrivePower(i)).put("turn", hardware.getTurnPower(i))
                    .put("mps", physics.wheelMps[wheel]).put("slip", physics.wheelSlipMps[wheel])
                    .put("stalled", module != null && module.isTurnStalled()));
        }

        // 8-3 其他
        Json values = new Json(), faultValues = new Json();
        for (Slider slider : sliders) values.put(slider.key, slider.getter.getAsDouble());
        faults.forEach(faultValues::put);
        return new Json().put("t", physics.tSec).put("paused", paused).put("playSpeed", playSpeed).put("crash", crash)
                .put("robot", robot).put("wheels", wheels).put("tele", teleJson()).put("auto", autoJson())
                .put("hub", hubJson()).put("turret", turretJson())
                .put("values", values).put("faults", faultValues).put("pathVersion", shownPathVersion())
                .put("live", liveJson()).put("boot", kBootId)
                .put("samples", samplesSince(sinceSec)).toString();
    }

    /** 正在跑的 OpMode 開放即時調整的數字 */
    private JSONObject liveJson() {
        try {
            return hubMode && hub.isActive() ? LiveTune.snapshot() : null;
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    /** 即時調整：有哪些 */
    private synchronized String live(String key, String value) {
        if ("pose".equals(key)) {
            String[] parts = value.split(",");
            if (parts.length != 3) throw new IllegalArgumentException("位置要 3 個數字");
            double deg = Double.parseDouble(parts[2]), headingRad = Math.toRadians(deg);
            double edgeX = toInches(RobotPhysics.halfSpan(headingRad)), edgeY = toInches(RobotPhysics.halfSpan(headingRad - Math.PI / 2));   // 不能擺進牆裡
            hub.placeCar(clamp(Double.parseDouble(parts[0]), edgeX, kFieldInches - edgeX),
                    clamp(Double.parseDouble(parts[1]), edgeY, kFieldInches - edgeY), deg);
        } else if (key != null) {
            LiveTune.set(key, value);
        }
        try {
            return LiveTune.describe().toString();
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    /** real = Driver Hub 分頁：顯示的是 OpMode 在轉的砲台，OpMode 沒在轉就停在原地 */
    private Json turretJson() {
        List<Json> list = new ArrayList<>();
        Alliance alliance = this.alliance;
        int half = this.half;
        if (hubMode) {
            // OpMode 自己有在瞄準時，籃框要跟它的一樣
            AimTarget aim = hub.getSolvedAim();
            if (aim != null) {
                alliance = aim.getAlliance();
                half = aim.getHalf();
            }
            list.add(new Json().put("x", turretConfigs[0].offsetXInches).put("y", turretConfigs[0].offsetYInches)
                    .put("deg", hub.getTurretDeg(physics.turretAngleRad)).put("targetDeg", hub.getTurretTargetDeg())
                    .put("aim", hub.getTurretAimInches()).put("distCm", Double.NaN));
            if (turrets.length == 2) {
                list.add(new Json().put("x", TurretConstants.kPairB.offsetXInches).put("y", TurretConstants.kPairB.offsetYInches)
                        .put("deg", hub.getSecondTurretDeg(hardware.second.turretAngleRad)).put("targetDeg", hub.getSecondTurretTargetDeg())
                        .put("aim", hub.getSecondTurretAimInches()).put("distCm", Double.NaN));
            }
        } else {
            for (TurretRig turret : turrets) {
                list.add(new Json().put("x", turret.xInches).put("y", turret.yInches)
                        .put("deg", turret.getAngleDeg()).put("targetDeg", turret.targetDeg)
                        .put("aim", new double[]{turret.aimXInches, turret.aimYInches})
                        .put("distCm", DistanceUnit.INCH.toCm(turret.distanceInches)));
            }
        }
        return new Json().put("real", hubMode).put("list", list)
                .put("red", alliance == Alliance.RED).put("half", half).put("twoPoints", twoPoints)
                .put("goalLeft", AimTarget.openingInHalf(alliance, -1)).put("goalRight", AimTarget.openingInHalf(alliance, 1));
    }

    private Json teleJson() {
        return new Json().put("fieldRelative", fieldRelative).put("pathCorrection", pathCorrection)
                .put("hold", !drive.isHeadingHoldEnabled() ? "off" : drive.isHoldingHeading() ? "locked" : "waiting")
                .put("holdDeg", Math.toDegrees(drive.getHoldTargetRad()))
                .put("stick", new double[]{drive.deadbandX, drive.deadbandY, drive.deadbandTurn})
                .put("ref", new double[]{drive.refXMps, drive.refYMps})
                .put("command", new double[]{drive.vxMps, drive.vyMps, drive.omegaRadPerSec});
    }

    private Json hubJson() {
        return new Json().put("on", hubMode).put("phase", hub.phase.name()).put("ready", hub.isReady()).put("tuner", hub.isTunerOnline())
                .put("opMode", hub.entry == null ? -1 : hub.entries.indexOf(hub.entry)).put("sec", hub.phaseSec)
                .put("text", hub.text).put("warning", RobotLog.getGlobalWarningMessage().message)
                .put("error", hub.error).put("notice", hub.notice);
    }

    private Json autoJson() {
        Json json = new Json().put("on", autoMode).put("route", routes.indexOf(route)).put("error", pathError);
        if (auto == null) return json.put("state", "IDLE");
        json.put("state", stoppedByUser ? "STOPPED" : auto.state.name()).put("elapsed", auto.elapsedSec)
                .put("index", auto.index).put("count", auto.commands.size());
        List<Json> results = new ArrayList<>();
        for (SegmentResult result : auto.results) results.add(result.toJson());
        json.put("results", results);
        SegmentCommand command = auto.commands.get(auto.index);
        if (command.isStarted()) {
            PathFollower follower = command.getFollower();
            json.put("label", command.segment.label)
                    .put("progress", follower.getProgressMeters()).put("length", command.segment.path.getLengthMeters())
                    .put("planned", follower.getPlannedMps())
                    .put("toEndCm", follower.getDistanceToEndMeters() * 100)
                    .put("lateralCm", follower.getLateralErrorMeters() * 100)
                    .put("headingErrDeg", Math.toDegrees(follower.getHeadingTrackErrorRad()))
                    .put("segSec", follower.getElapsedSec()).put("timeout", follower.getTimeoutSec());
        }
        return json;
    }

    private List<double[]> samplesSince(double sinceSec) {
        int from = sampleCount;
        int oldest = Math.max(0, sampleCount - kSampleCapacity);
        while (from > oldest && samples[(from - 1) % kSampleCapacity][0] > sinceSec) from--;
        List<double[]> rows = new ArrayList<>();
        for (int i = from; i < sampleCount; i++) rows.add(samples[i % kSampleCapacity]);
        return rows;
    }

    private static double toInches(double meters) {
        return DistanceUnit.METER.toInches(meters);
    }

    static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    // =====================================================================
    // 9. 內部類別
    // =====================================================================

    // 9-1 跑一次路線：順序跟 Swerve_CustomAuto 的狀態機一樣，順便記錄每段的成績
    static final class AutoRun {
        enum State { RUN, WAIT, DONE, FAULT }

        final List<SegmentCommand> commands = new ArrayList<>();
        final List<SegmentResult> results = new ArrayList<>();
        State state = State.RUN;
        int index = 0;
        double elapsedSec = 0.0;
        private final SwerveSubsystem swerve;
        private final RobotPhysics physics;
        private double waitSec = 0.0;

        AutoRun(SwerveSubsystem swerve, RobotPhysics physics, List<PathSegment> segments, AutoGains gains) {
            this.swerve = swerve;
            this.physics = physics;
            commands.addAll(SegmentCommand.createAll(swerve, segments, gains));
        }

        boolean isRunning() {
            return state == State.RUN || state == State.WAIT;
        }

        double getPlannedMps() {
            return state == State.RUN ? Math.abs(commands.get(index).getFollower().getPlannedMps()) : 0.0;
        }

        /** 每圈呼叫一次，在 swerve.periodic() 之後 */
        void step(double dtSec) {
            if (isRunning()) elapsedSec += dtSec;
            if (isRunning() && swerve.isPoseLost()) state = State.FAULT;
            if (state == State.RUN) {
                driveSegment(dtSec);
            } else if (state == State.WAIT) {
                PathSegment next = commands.get(index).segment;
                if (next.isTurn() || swerve.aimWheels(next.path.getStartTangentRad())) swerve.stopModules();
                waitSec -= dtSec;
                if (waitSec <= 0.0) state = State.RUN;
            } else {
                swerve.stopModules();
            }
        }

        private void driveSegment(double dtSec) {
            SegmentCommand command = commands.get(index);
            if (!command.isStarted()) {
                command.initialize();
                results.add(new SegmentResult(command));
            }
            command.execute();
            results.get(index).update(physics, dtSec);
            if (!command.isFinished()) return;

            command.end(false);
            waitSec = command.runEndAction();
            if (index == commands.size() - 1) {
                state = State.DONE;
                return;
            }
            index++;
            if (waitSec > 0.0) state = State.WAIT;
        }
    }

    // 9-2 一段的成績：全部用「車子真正的位置」算，不是程式自己認為的位置
    static final class SegmentResult {
        private static final double kAccelFilterSec = 0.03;   // 加速度的平滑時間
        final SegmentCommand command;
        double overshootCm, lateralCm, errorCm, errorDeg, trackDeg, maxMps, maxAccelMps2, maxDecelMps2;
        private double lastMps = -1.0, accelMps2 = 0.0;

        SegmentResult(SegmentCommand command) {
            this.command = command;
        }

        void update(RobotPhysics physics, double dtSec) {
            // 9-2-1 離終點多遠
            PathSegment segment = command.segment;
            double dx = physics.x - segment.targetPose.getX(), dy = physics.y - segment.targetPose.getY();
            double endRad = segment.path.getEndTangentRad();
            if (!segment.isTurn()) {
                overshootCm = Math.max(overshootCm, 100 * (dx * Math.cos(endRad) + dy * Math.sin(endRad)));
            }
            errorCm = 100 * Math.hypot(dx, dy);
            errorDeg = Math.toDegrees(SwerveMath.angleWrapRad(physics.headingRad - segment.targetPose.getHeading()));
            lateralCm = Math.max(lateralCm, 100 * Math.abs(command.getFollower().getLateralErrorMeters()));
            if (!segment.isTurn()) {
                trackDeg = Math.max(trackDeg, Math.abs(Math.toDegrees(command.getFollower().getHeadingTrackErrorRad())));
            }

            // 9-2-2 車速與加減速
            double mps = Math.hypot(physics.vx, physics.vy);
            if (lastMps >= 0.0) accelMps2 += ((mps - lastMps) / dtSec - accelMps2) * Math.min(1.0, dtSec / kAccelFilterSec);
            lastMps = mps;
            maxMps = Math.max(maxMps, mps);
            maxAccelMps2 = Math.max(maxAccelMps2, accelMps2);
            maxDecelMps2 = Math.max(maxDecelMps2, -accelMps2);
        }

        Json toJson() {
            return new Json().put("label", command.segment.label)
                    .put("result", command.getFollower().getResult().name())
                    .put("sec", command.getFollower().getElapsedSec())
                    .put("overshootCm", overshootCm).put("lateralCm", lateralCm)
                    .put("errorCm", errorCm).put("errorDeg", errorDeg)
                    .put("maxMps", maxMps).put("maxDecel", maxDecelMps2);
        }
    }

    // 9-3 一條測試路線
    static final class Route {
        final String id, label;
        final Function<AutoGains, PathBuilder> builder;

        Route(String id, String label, Function<AutoGains, PathBuilder> builder) {
            this.id = id;
            this.label = label;
            this.builder = builder;
        }
    }

    // 9-4 網頁上的一根滑桿
    private static final class Slider {
        final String group, key, label, unit, constantName, hint;
        final double min, max, step;
        double savedValue;
        final DoubleSupplier getter;
        final DoubleConsumer setter;

        Slider(String group, String key, String label, String unit, double min, double max, double step,
               DoubleSupplier getter, DoubleConsumer setter, String constantName, String hint) {
            this.group = group;
            this.key = key;
            this.label = label;
            this.unit = unit;
            this.min = min;
            this.max = max;
            this.step = step;
            this.getter = getter;
            this.setter = setter;
            this.constantName = constantName;
            this.hint = hint;
            savedValue = getter.getAsDouble();
        }

        void set(double value) {
            setter.accept(clamp(value, min, max));
        }

        boolean isSwitch() {
            return min == 0 && max == 1 && step == 1;
        }

        Json toJson() {
            return new Json().put("group", group).put("key", key).put("label", label).put("unit", unit)
                    .put("min", min).put("max", max).put("step", step).put("def", savedValue)
                    .put("constant", constantName).put("hint", hint);
        }
    }

    // 9-5 最小的 JSON 產生器：數字留 4 位小數，NaN 變成 null
    private static final class Json {
        private final Map<String, String> fields = new TreeMap<>();

        Json put(String key, Object value) {
            fields.put(key, write(value));
            return this;
        }

        private static String write(Object value) {
            if (value instanceof Double) {
                double number = (Double) value;
                return Double.isNaN(number) || Double.isInfinite(number) ? "null"
                        : String.valueOf(Math.round(number * 1e4) / 1e4);
            }
            if (value instanceof String) {
                return "\"" + ((String) value).replace("\\", "\\\\").replace("\"", "\\\"")
                        .replace("\n", "\\n").replace("\r", "").replace("\t", " ") + "\"";
            }
            if (value instanceof double[]) {
                List<Double> list = new ArrayList<>();
                for (double number : (double[]) value) list.add(number);
                return write(list);
            }
            if (value instanceof List) {
                List<String> parts = new ArrayList<>();
                for (Object item : (List<?>) value) parts.add(write(item));
                return "[" + String.join(",", parts) + "]";
            }
            return String.valueOf(value);   // 整數、布林、Json
        }

        @Override
        public String toString() {
            List<String> parts = new ArrayList<>();
            fields.forEach((key, value) -> parts.add("\"" + key + "\":" + value));
            return "{" + String.join(",", parts) + "}";
        }
    }
}
