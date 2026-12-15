package desktopsim;

import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;

import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.controller.PIDController;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.controller.wpilibcontroller.SimpleMotorFeedforward;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveModuleState;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.util.MathUtils;
import org.firstinspires.ftc.teamcode.Swerve.HeadingHoldGains;
import org.firstinspires.ftc.teamcode.Swerve.VectorSlewRateLimiter;
import org.firstinspires.ftc.teamcode.Swerve.auto.AutoMath;
import org.firstinspires.ftc.teamcode.Swerve.auto.AutoGains;
import org.firstinspires.ftc.teamcode.Swerve.auto.AutoMath;
import org.firstinspires.ftc.teamcode.Swerve.auto.BezierCurve;
import org.firstinspires.ftc.teamcode.Swerve.auto.CurveFollower;
import org.firstinspires.ftc.teamcode.Swerve.auto.DriveToPoseController;
import org.firstinspires.ftc.teamcode.Swerve.auto.FieldSpeeds;
import org.firstinspires.ftc.teamcode.Swerve.auto.HeadingController;
import org.firstinspires.ftc.teamcode.Swerve.auto.PathBuilder;
import org.firstinspires.ftc.teamcode.Swerve.auto.PathSegment;
import org.firstinspires.ftc.teamcode.Swerve.auto.PinpointWatchdog;
import org.firstinspires.ftc.teamcode.Swerve.config.PidfGains;
import org.firstinspires.ftc.teamcode.Swerve.config.PodConfig;

import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Random;

/**
 * 電腦版 Swerve 模擬器（不接機器人，用電腦上的搖桿測試計算）
 *
 *   直接使用 TeamCode 裡的真實類別：
 *     Constants（尺寸、速度上限、PIDF、死區、加速度限制、前饋、Auto 常數）
 *     SolversLib：ChassisSpeeds / SwerveDriveKinematics /
 *                 SwerveModuleState.optimize / PIDController / SimpleMotorFeedforward
 *     Swerve/auto：PathBuilder / DriveToPoseController / CurveFollower / BezierCurve /
 *                  PinpointWatchdog（AUTO 模式，純計算類別原封不動拿來跑）
 *   無法直接使用的（需要硬體）就照抄邏輯，並註明對應原始檔：
 *     SwerveJoystickCmd.execute() / applyHeadingHold()、SwerveSubsystem.drive() / setModuleStates()、
 *     SwerveModule.setDesiredState() / applyState() / calculateTurn()、
 *     Swerve_PoseAuto 每圈流程（計畫 1-5）
 *   ! 修改上面這些方法時，這裡要一起改，否則模擬結果跟實車不同
 *
 *   可以注入硬體故障（馬達反轉、伺服反轉、offset 偏差、陀螺儀反向、低電量、Pinpoint 掉線…），
 *   看程式在「硬體裝錯 / 設定錯」時會出現什麼症狀。
 *
 *   搖桿由瀏覽器的 Gamepad API 讀取，透過 HTTP 傳給這支程式。
 *   打開 http://localhost:8780 即可。
 *
 * 檔案分區：
 *   1. 欄位：模擬設定
 *   2. 欄位：故障設定（全車）
 *   3. 欄位：模擬狀態
 *   4. 欄位：AUTO 模式
 *   5. 主程式 / HTTP
 *   6. 主迴圈（對應 Swerve_TeleOp / Swerve_PoseAuto 的 while 迴圈）
 *   7. 搖桿駕駛（對應 SwerveJoystickCmd.execute）
 *   7-5 Heading hold（對應 SwerveJoystickCmd 7. applyHeadingHold）
 *   8. AUTO 模式（對應 Swerve_PoseAuto 每圈流程）
 *   9. 示範路徑（PathBuilder，Pedro 座標 in / deg）
 *  10. 底盤輸出（對應 SwerveSubsystem.drive / setModuleStates）
 *  11. 物理模擬（假的機器人 + 假 Pinpoint）
 *  12. 自動檢查
 *  13. JSON 輸出
 *  14. 工具方法
 *  15. 內部類別：Fault（單顆模組的故障）
 *  16. 內部類別：SimModule（對應 SwerveModule + 假硬體）
 */
public class SwerveDesktopSim {

    // =====================================================================
    // 1. 欄位：模擬設定
    // =====================================================================

    private static final int kPort = 8780; // ! 不可用 8765：那是 tools/pidf_tuner 儀表板的 port

    // * 假伺服：power 1.0 時每秒轉幾 rad，預設用 Axon MAX MK2 官方無負載轉速
    // *   官方規格（goBILDA / ServoCity）：4.8 V 0.14 s/60°、6.0 V 0.12 s/60°、7.4 V 0.10 s/60°、8.4 V 0.09 s/60°
    // *   換算：4.8 V ≈ 7.5、5 V ≈ 7.7、6 V ≈ 8.7、7.4 V ≈ 10.5、8.4 V ≈ 11.6 rad/s
    // * 轉向伺服接在 REV Servo Hub，預設輸出 6 V（FTC SDK 不能改電壓）→ 直接用 6 V 規格 0.12 s/60°
    // *   （接 Control Hub 伺服埠時是 5 V ≈ 0.1367 s/60° ≈ 7.66 rad/s，可在網頁 servoSpeed 改）
    // ! 這是無負載轉速：輪子壓在地上轉向時有摩擦，實車會再慢一些
    private static final double kServoSpecSecPer60Deg = 0.12;  // 單位 s / 60°（6 V，Servo Hub 預設）
    private static final double kServoDefaultRadPerSec = Math.toRadians(60.0) / kServoSpecSecPer60Deg; // 單位 rad/s（≈ 8.73）
    private double servoMaxRadPerSec = kServoDefaultRadPerSec;

    // * 假伺服死區：|power| 低於此值伺服不動，超過後轉速 ∝ (|power| − 死區)，power 1.0 時仍是最高轉速
    // * 預設 0.45：實車 pidf_tuner（history_20261213_123926）四顆 kF 都收斂在 0.46 ~ 0.49 且不抖，
    // *   表示實車伺服（含輪子壓地摩擦）約要 0.45 的 power 才開始轉
    // ! 舊版模擬器沒有死區：kF = 0.5 時最小轉速就有 0.5 × 最高轉速 ≈ 250°/s，
    // ! 一圈 15 ms 走 3.8°，永遠跳不進 ±1° 的死區 → 伺服在目標兩側來回抖（v-t 圖劇烈晃動）
    // 單位 power，範圍 0 ~ 0.9；可在網頁 servoDeadband 改
    private static final double kServoDefaultDeadbandPower = 0.45;
    private double servoDeadbandPower = kServoDefaultDeadbandPower;

    // 1-1 模擬電池電壓（單位 V）：真實底盤 = voltageSensor 讀值；預設標稱電壓（12 V）
    // * 實際輪速 = 功率 × 電壓 換算成 12 V 功率，再用 Constants 的 kS / kV 反推（假設前饋量得準）
    private double simBatteryVolts = DriveConstants.kNominalVoltageVolts;

    // 1-2 駕駛視角（對應 SwerveSubsystem.kDriverForwardHeadingRad）
    // ! 真實程式的換算在 SwerveSubsystem（private），模擬器無法拿到，只能在這裡再換算一次
    private static final double kDriverForwardHeadingRad =
            Math.toRadians(TeleOpStartConstants.kDriverForwardHeadingDeg);
    private static final double kDriverForwardCos = Math.cos(kDriverForwardHeadingRad);
    // * 起步對齊門檻（對應 SwerveJoystickCmd 2-0-1，deg → rad 只在這裡換算一次）
    private static final double kDriveAlignToleranceRad = Math.toRadians(OIConstants.kDriveAlignToleranceDeg);
    private static final double kDriverForwardSin = Math.sin(kDriverForwardHeadingRad);

    // 1-3 AUTO 模式設定
    private static final double kFakeActionSec = 0.3;     // 單位 s：每段到點後「做動作」的假等待時間
    private static final double kPushMeters = 0.20;       // 單位 m：「推車」按鈕把車往側面推多遠

    // =====================================================================
    // 2. 欄位：故障設定（全車），單顆模組的故障在 Fault 類別
    // =====================================================================

    private boolean gyroReversed = false;       // 陀螺儀方向反（例如 Hub 方向設錯）
    private double gyroDriftDegPerSec = 0.0;    // 陀螺儀漂移（deg/s）
    private boolean gyroMissing = false;        // 找不到陀螺儀（GyroType.NONE，朝向固定 0）
    private boolean pinpointDropout = false;    // Pinpoint 掉線（狀態不是 READY，位置 / 朝向凍結）
    private int swapMode = 0;                   // 硬體名稱對調：0 無、1 FL↔FR、2 FL↔BL、3 FL↔BR、4 FR↔BR
    private long loopPeriodMs = 15;             // OpMode 一圈的時間（太慢時 PID 容易振盪）

    private final Fault[] faults = {new Fault(), new Fault(), new Fault(), new Fault()};

    // =====================================================================
    // 3. 欄位：模擬狀態
    // =====================================================================

    // 3-1 搖桿輸入（瀏覽器傳來，FTC 慣例：往前推 = 負、往右推 = 正）
    private double inLx, inLy, inRx;
    private boolean inA, inLb, inB;
    private boolean prevA, prevLb, prevB;
    private long lastInputMs = 0;

    // 3-2 駕駛狀態
    private boolean fieldRelative = true;               // 對應 Swerve_TeleOp.fieldRelative
    // * 平移用 VectorSlewRateLimiter（跟 SwerveJoystickCmd 同一個類別，只限起步加速），旋轉不限制
    private final VectorSlewRateLimiter translationLimiter =
            new VectorSlewRateLimiter(OIConstants.kTeleDriveMaxAccelerationUnitsPerSecond);

    // 3-2-1 Heading hold 狀態（對應 SwerveJoystickCmd 2-2，B 鍵切換）
    // * 調參值用 HeadingHoldGains.defaults()（= OIConstants 5-5），跟 TeleOp 同一份來源
    // * 計時用模擬時間 simTimeSec（實車用 ElapsedTime，模擬器正常速度下兩者相同）
    private final HeadingHoldGains holdGains = HeadingHoldGains.defaults();
    private boolean headingHoldEnabled = OIConstants.kHeadingHoldEnabledDefault;
    private boolean holdingHeading = false;     // true = 正在鎖方向
    private double holdTargetRad = 0.0;         // 單位 rad：要鎖住的車頭方向
    private double releaseStartSec = 0.0;       // 單位 s：放開旋轉搖桿的模擬時間
    private double holdOmegaRadPerSec = 0.0;    // 單位 rad/s：heading hold 之後送給 drive() 的旋轉速度（顯示用）

    // 3-3 假機器人（場地座標：+x 往前遠離聯盟牆，+y 往左，逆時針為正）
    private double poseX, poseY, trueHeadingRad;
    private double gyroRawRad = 0.0;                    // 陀螺儀自己累積的角度（含反向 / 漂移）
    private double gyroZeroRad = 0.0;                   // 重設朝向時的陀螺儀原始讀值（扣掉設定的朝向）
    // * 重設朝向那一刻「真實朝向 − 程式朝向」：用來把程式的場地方向換回真實場地方向（9-4 方向檢查）
    private double trueMinusGyroAtResetRad = 0.0;

    // 3-4 假 Pinpoint 里程計（程式讀到的位置；朝向 = 陀螺儀）
    // * 用「機器人座標實際速度 × 程式讀到的朝向」積分，陀螺儀故障會跟著讓位置歪掉，跟實車一樣
    private double odomX, odomY, odomHeadingRad;

    // 3-5 四顆模組（陣列順序 = 程式裡的 FL, FR, BL, BR）
    private final SimModule[] modules = new SimModule[4];
    private int[] physicalIndex = {0, 1, 2, 3};         // 程式的第 i 顆模組，實際裝在哪個位置

    // 3-6 中間計算結果（給畫面顯示）
    private double dbX, dbY, dbT;                       // 死區後
    private double slX, slY, slT;                       // SlewRateLimiter 後（-1 ~ 1）
    private double cmdVx, cmdVy, cmdOmega;              // 搖桿換算的速度（駕駛視角轉換前）
    private double driveVx, driveVy, driveOmega;        // 實際送進 drive() 的速度（場地或機器人座標）
    private double driveDtSec;                          // 送進 drive() 的 dt（TeleOp / Auto 都 clamp 到 kMaxControlDtSec）
    private ChassisSpeeds robotSpeeds = new ChassisSpeeds();
    private final SwerveModuleState[] rawStates = new SwerveModuleState[4];   // 運動學結果
    private final SwerveModuleState[] normStates = new SwerveModuleState[4];  // normalize 後
    private double normalizeScale = 1.0;
    private double driveScale = 1.0;      // 四輪平均 |cos(輪向誤差)|（對應 SwerveSubsystem.lastDriveScale）
    private double compVolts = DriveConstants.kNominalVoltageVolts;           // 補償用電壓 (V)
    private double achievableMps = DriveConstants.kMaxAchievableSpeedMps;     // normalize 用的可達速度
    private ChassisSpeeds actualRobotSpeeds = new ChassisSpeeds();
    private double actualFieldVx, actualFieldVy;
    private final double[] slipMps = new double[4];     // 各實體位置的輪子打滑速度
    private double loopDtMs;

    // 3-7 v-t 圖紀錄（每圈一筆，網頁用 /vt?since= 抓新的）
    // * 每筆：[模擬時間 s, 再每顆模組 4 個值：驅動目標 m/s、驅動實際 m/s、伺服指令 deg/s、伺服實際 deg/s]
    // * 放在模擬器這邊記錄，網頁更新比 loop 慢也不會漏點
    private static final int kVtCapacity = 4000;        // 約 60 s（loop 15 ms）
    private static final int kVtWidth = 1 + 4 * 4;
    private final double[][] vtBuf = new double[kVtCapacity][kVtWidth];
    private int vtHead = 0;                             // 下一筆要寫的位置
    private int vtCount = 0;
    private double simTimeSec = 0.0;                    // 單位 s：模擬時間（只增不減，網頁用它判斷哪些是新紀錄）

    private final Random random = new Random();
    private volatile String latestJson = "{}";

    // =====================================================================
    // 4. 欄位：AUTO 模式
    // =====================================================================

    private enum AutoState {
        IDLE,       // 已選路徑，車子放在起點，等 Start
        RUNNING,    // 正在跑某一段
        ACTION,     // 到點，停車做動作（假等待 kFakeActionSec）
        DONE,       // 全部跑完
        STOPPED,    // 使用者按 Stop
        ABORTED     // Pinpoint 掉線，Auto 結束（規則 C）
    }

    // 4-1 模式與狀態
    private boolean autoMode = false;                   // false = TeleOp（搖桿）、true = AUTO
    private AutoState autoState = AutoState.IDLE;
    private String autoMessage = "";

    // 4-2 控制器（真實類別）；網頁改的是同一個 AutoGains，控制器即時生效
    // ! BezierCurve 的速度表在建立時就算好，改 maxDecel / maxLateralAccel 要重建路徑才會生效
    private final AutoGains autoGains = AutoGains.defaults();
    private DriveToPoseController driveToPose = new DriveToPoseController(autoGains);
    private CurveFollower curveFollower = new CurveFollower(autoGains);
    // * 對應 Swerve_PoseAuto 的 autoWatchdog：整場 Auto 共用一個，只在 Start 時 reset
    private final PinpointWatchdog watchdog = new PinpointWatchdog(AutoConstants.kPinpointFaultSamples);

    // 4-3 路徑
    private int demoIndex = 0;
    private Pose2d autoStartPose = new Pose2d(0.0, 0.0, 0.0);
    private List<PathSegment> segments = Collections.emptyList();
    private int pathVersion = 0;
    private volatile String pathJson = "{}";

    // 4-4 執行狀態
    private int segIndex = 0;
    private double actionTimerSec = 0.0;
    private int actionsRun = 0;
    private double autoElapsedSec = 0.0;
    private double segElapsedSec = 0.0;
    private FieldSpeeds lastAutoSpeeds = FieldSpeeds.zero();
    private double segMaxActualSpeedMps = 0.0;          // 這段實際最快速度（物理模擬）
    private double segMaxCmdSpeedMps = 0.0;             // 這段控制器輸出的最大平移速度

    // =====================================================================
    // 5. 主程式 / HTTP
    // =====================================================================

    public static void main(String[] args) throws Exception {
        Path webDir = Paths.get(args.length > 0 ? args[0] : "web").toAbsolutePath();
        SwerveDesktopSim sim = new SwerveDesktopSim();
        sim.reset();
        sim.rebuildPath();

        // * 第 2 個參數可以指定 port（預設 kPort），同時開兩個模擬器比較用
        int port = args.length > 1 ? Integer.parseInt(args[1]) : kPort;
        HttpServer server = HttpServer.create(new InetSocketAddress("127.0.0.1", port), 0);

        // 5-1 網頁
        server.createContext("/", ex -> {
            byte[] html = Files.readAllBytes(webDir.resolve("index.html"));
            send(ex, 200, "text/html; charset=utf-8", html);
        });

        // 5-1b 場地圖
        server.createContext("/field.png", ex -> {
            byte[] png = Files.readAllBytes(webDir.resolve("field.png"));
            send(ex, 200, "image/png", png);
        });

        // 5-2 瀏覽器送搖桿：body = "lx,ly,rx,a,lb"，回傳最新狀態 JSON
        server.createContext("/input", ex -> {
            String body = readBody(ex);
            sim.setInput(body);
            send(ex, 200, "application/json", sim.latestJson.getBytes(StandardCharsets.UTF_8));
        });

        // 5-2-1 v-t 圖資料：/vt?since=上次最後一筆的時間，回傳之後的紀錄
        server.createContext("/vt", ex -> {
            Map<String, String> q = parseQuery(ex.getRequestURI().getRawQuery());
            double since = -1.0;
            try { since = Double.parseDouble(q.getOrDefault("since", "-1")); } catch (NumberFormatException ignored) { }
            String json;
            synchronized (sim) { json = sim.buildVtJson(since); }
            send(ex, 200, "application/json", json.getBytes(StandardCharsets.UTF_8));
        });

        // 5-3 重設位置（故障設定保留；AUTO 模式時放回路徑起點）
        server.createContext("/reset", ex -> {
            synchronized (sim) {
                sim.reset();
                if (sim.autoMode) sim.resetAuto();
            }
            send(ex, 200, "text/plain", "ok".getBytes(StandardCharsets.UTF_8));
        });

        // 5-4 設定：/set?m=0&k=driveReversed&v=1（m = -1 全車設定、m = -2 Auto 調參值）
        server.createContext("/set", ex -> {
            Map<String, String> q = parseQuery(ex.getRequestURI().getRawQuery());
            synchronized (sim) { sim.applySetting(q.get("m"), q.get("k"), q.get("v")); }
            send(ex, 200, "text/plain", "ok".getBytes(StandardCharsets.UTF_8));
        });

        // 5-5 清除所有故障
        server.createContext("/clear", ex -> {
            synchronized (sim) { sim.clearFaults(); }
            send(ex, 200, "text/plain", "ok".getBytes(StandardCharsets.UTF_8));
        });

        // 5-6 AUTO 指令：/auto?cmd=mode|demo|start|stop|reset|push&v=...
        server.createContext("/auto", ex -> {
            Map<String, String> q = parseQuery(ex.getRequestURI().getRawQuery());
            synchronized (sim) { sim.autoCommand(q.get("cmd"), q.get("v")); }
            send(ex, 200, "text/plain", "ok".getBytes(StandardCharsets.UTF_8));
        });

        // 5-7 路徑幾何（取樣點、速度表）：只在 pathVersion 改變時由網頁抓一次
        server.createContext("/path", ex ->
                send(ex, 200, "application/json", sim.pathJson.getBytes(StandardCharsets.UTF_8)));

        server.start();
        System.out.println("Swerve simulator: http://localhost:" + port);

        // 5-8 主迴圈
        long last = System.nanoTime();
        while (true) {
            long now = System.nanoTime();
            double dt = (now - last) / 1e9;
            last = now;
            long period;
            synchronized (sim) {
                sim.loop(dt);
                sim.recordVt();
                sim.latestJson = sim.buildJson();
                period = sim.loopPeriodMs;
            }
            Thread.sleep(period);
        }
    }

    private synchronized void setInput(String csv) {
        String[] p = csv.trim().split(",");
        if (p.length < 5) return;
        inLx = parse(p[0]);
        inLy = parse(p[1]);
        inRx = parse(p[2]);
        inA = p[3].trim().equals("1");
        inLb = p[4].trim().equals("1");
        inB = p.length > 5 && p[5].trim().equals("1");   // * 舊版網頁沒傳 B 時當作沒按
        lastInputMs = System.currentTimeMillis();
    }

    private void reset() {
        poseX = kSimStartXInches / kOneMeterInches; poseY = kSimStartYInches / kOneMeterInches; trueHeadingRad = 0;
        gyroRawRad = 0; gyroZeroRad = 0; trueMinusGyroAtResetRad = 0;
        odomX = poseX; odomY = poseY; odomHeadingRad = 0;
        PodConfig[] pods = DriveConstants.kAllPods;
        for (int i = 0; i < 4; i++) modules[i] = new SimModule(pods[i], faults[i]);
        actualRobotSpeeds = new ChassisSpeeds();
        createLimiters();
    }

    private void clearFaults() {
        for (int i = 0; i < 4; i++) faults[i].clear();
        gyroReversed = false;
        gyroDriftDegPerSec = 0;
        gyroMissing = false;
        setPinpointDropout(false);
        swapMode = 0;
        updateSwap();
        loopPeriodMs = 15;
        servoMaxRadPerSec = kServoDefaultRadPerSec;
        servoDeadbandPower = kServoDefaultDeadbandPower;
        simBatteryVolts = DriveConstants.kNominalVoltageVolts;
    }

    /** 套用網頁傳來的一個設定值 */
    private void applySetting(String m, String k, String v) {
        if (m == null || k == null || v == null) return;
        int idx;
        double val;
        try {
            idx = Integer.parseInt(m);
            val = Double.parseDouble(v);
        } catch (NumberFormatException e) {
            return;
        }
        if (Double.isNaN(val) || Double.isInfinite(val)) return;
        boolean on = val != 0;

        // 5-9 Auto 調參值（同一個 AutoGains，控制器下一圈就用新值）
        if (idx == -2) {
            applyAutoGain(k, val);
            return;
        }

        // 5-10 全車設定
        if (idx < 0) {
            switch (k) {
                case "gyroReversed": gyroReversed = on; break;
                case "gyroDrift": gyroDriftDegPerSec = val; break;
                case "gyroMissing": gyroMissing = on; break;
                case "pinpointDropout": setPinpointDropout(on); break;
                case "swap": swapMode = (int) val; updateSwap(); break;
                case "loopMs": loopPeriodMs = (long) MathUtils.clamp(val, 5, 200); break;
                case "servoSpeed": servoMaxRadPerSec = MathUtils.clamp(val, 0.5, 30); break;
                case "servoDeadband": servoDeadbandPower = MathUtils.clamp(val, 0.0, 0.9); break;
                case "batteryVolts": simBatteryVolts = MathUtils.clamp(val, 6.0, 14.5); break;
                default: break;
            }
            return;
        }

        // 5-11 單顆模組故障
        if (idx > 3) return;
        Fault f = faults[idx];
        switch (k) {
            case "driveReversed": f.driveReversed = on; break;
            case "servoReversed": f.servoReversed = on; break;
            case "encoderReversed": f.encoderReversed = on; break;
            case "offsetErrDeg": f.offsetErrDeg = val; break;
            case "voltsErrPct": f.voltsErrPct = val; break;
            case "stiction": f.stiction = MathUtils.clamp(val, 0, 1); break;
            case "servoScale": f.servoScale = MathUtils.clamp(val, 0, 3); break;
            case "driveScale": f.driveScale = MathUtils.clamp(val, 0, 3); break;
            case "noiseDeg": f.noiseDeg = Math.max(0, val); break;
            case "encoderDead": f.encoderDead = on; break;
            default: break;
        }
    }

    /** Auto 調參值（網頁 m = -2） */
    private void applyAutoGain(String k, double val) {
        boolean curveTableChanged = false;
        switch (k) {
            case "kPTranslation": autoGains.kPTranslation = clamp(val, 0.0, 50.0); break;
            case "kPTheta": autoGains.kPTheta = clamp(val, 0.0, 30.0); break;
            case "kFThetaRadPerSec": autoGains.kFThetaRadPerSec = clamp(val, 0.0, 1.0); break;
            case "pathEndTimeoutSec": autoGains.pathEndTimeoutSec = clamp(val, 0.1, 3.0); break;
            case "maxDecelMps2":
                autoGains.maxDecelMps2 = clamp(val, 0.05, 10.0);
                curveTableChanged = true;
                break;
            case "kPCrossTrack": autoGains.kPCrossTrack = clamp(val, 0.0, 20.0); break;
            case "maxLateralAccelMps2":
                autoGains.maxLateralAccelMps2 = clamp(val, 0.05, 10.0);
                curveTableChanged = true;
                break;
            default: return;
        }
        // * 曲線速度表在 BezierCurve 建立時算好：沒在跑就立刻重建，跑到一半則下次 Start 才生效
        if (curveTableChanged) {
            if (isAutoRunning()) {
                autoMessage = "曲線速度表（maxDecel / maxLateralAccel）下次 Start 才重建";
            } else {
                rebuildPath();
            }
        }
    }

    /** Pinpoint 掉線開關；恢復時朝向跟陀螺儀重新同步 */
    private void setPinpointDropout(boolean on) {
        pinpointDropout = on;
        if (!on) odomHeadingRad = getGyroHeadingRad();
    }

    /** 硬體名稱對調：程式的第 i 顆模組實際控制的是哪個位置的硬體 */
    private void updateSwap() {
        int[] p = {0, 1, 2, 3};
        int a = -1, b = -1;
        switch (swapMode) {
            case 1: a = 0; b = 1; break;   // FL ↔ FR
            case 2: a = 0; b = 2; break;   // FL ↔ BL
            case 3: a = 0; b = 3; break;   // FL ↔ BR
            case 4: a = 1; b = 3; break;   // FR ↔ BR
            default: break;
        }
        if (a >= 0) { p[a] = b; p[b] = a; }
        physicalIndex = p;
    }

    // =====================================================================
    // 6. 主迴圈（對應 Swerve_TeleOp / Swerve_PoseAuto 的 while 迴圈）
    // =====================================================================

    private void loop(double dt) {
        loopDtMs = dt * 1000;
        simTimeSec += dt;

        // 6-1 搖桿超過 0.5 秒沒更新（網頁關掉 / 搖桿斷線）→ 當作放開
        if (System.currentTimeMillis() - lastInputMs > 500) {
            inLx = inLy = inRx = 0; inA = inLb = inB = false;
        }

        // 6-2 先讓假機器人依「目前實際輪子狀態」移動一步（相當於真實世界 + swerve.periodic() 讀感測器）
        stepPhysics(dt);

        // 6-3 AUTO 模式：搖桿不用，改跑路徑
        if (autoMode) {
            prevA = inA; prevLb = inLb; prevB = inB;
            autoLoop(dt);
            return;
        }

        // 6-4 handleButtons()：A 重設駕駛視角（resetDriverForward）、LB 切換模式（按下瞬間觸發）
        // * A 跟 TeleOp 一樣要一起清掉 heading hold 目標，不然會轉回舊座標系的角度
        if (inA && !prevA) {
            resetDriverForward();
            resetHeadingHold();
        }
        // 6-4-1 B：heading hold 開 / 關（對應 toggleHeadingHold）
        if (inB && !prevB) {
            headingHoldEnabled = !headingHoldEnabled;
            resetHeadingHold();
        }
        if (inLb && !prevLb) fieldRelative = !fieldRelative;
        prevA = inA; prevLb = inLb; prevB = inB;

        // 6-5 joystickCmd.execute()，搖桿符號跟 Swerve_TeleOp 一樣全部加負號
        execute(-inLy, -inLx, -inRx, fieldRelative, dt);
    }

    /** 對應 SwerveSubsystem.resetDriverForward()：朝向設成駕駛視角（預設 0° = 舊的 zeroHeading） */
    private void resetDriverForward() {
        gyroZeroRad = gyroRawRad - kDriverForwardHeadingRad;
        trueMinusGyroAtResetRad = trueHeadingRad - kDriverForwardHeadingRad;
        if (!pinpointDropout) odomHeadingRad = getGyroHeadingRad();
    }

    /** 陀螺儀讀到的朝向 (rad, -π ~ π)，含反向 / 漂移故障 */
    private double getGyroHeadingRad() {
        if (gyroMissing) return 0.0;
        return angleWrap(gyroRawRad - gyroZeroRad);
    }

    /** 對應 SwerveSubsystem.getHeading()：里程計朝向（Pinpoint 掉線時凍結） */
    private double getRobotHeadingRad() {
        return odomHeadingRad;
    }

    // =====================================================================
    // 7. 搖桿駕駛（照抄 SwerveJoystickCmd.execute）
    // =====================================================================

    private void execute(double xIn, double yIn, double turnIn, boolean fieldOriented, double dtSec) {
        // 7-1 死區
        dbX = applyDeadband(xIn);
        dbY = applyDeadband(yIn);
        dbT = applyDeadband(turnIn);
        boolean rawTurningIsZero = (dbT == 0.0);

        // 7-1-1 平移向量長度限制在 1
        double[] clamped = VectorSlewRateLimiter.clampToUnitCircle(dbX, dbY);

        // 7-2 平移只限起步加速（真實類別 VectorSlewRateLimiter），旋轉不限制，再乘上速度上限
        // * 起步對齊（對應 SwerveJoystickCmd 4-3）：任一顆輪向誤差 > 門檻時速度不再變大
        double maxAlignErrorRad = 0.0;
        for (SimModule m : modules) {
            maxAlignErrorRad = Math.max(maxAlignErrorRad, Math.abs(angleWrap(m.optAngleRad - m.measuredRad)));
        }
        boolean wheelsMisaligned = OIConstants.kDriveAlignEnabled && maxAlignErrorRad > kDriveAlignToleranceRad;
        translationLimiter.calculate(clamped[0], clamped[1], dtSec, wheelsMisaligned);
        slX = translationLimiter.getX();
        slY = translationLimiter.getY();
        slT = dbT;
        cmdVx = slX * OIConstants.kTeleDriveMaxSpeedMetersPerSecond;
        cmdVy = slY * OIConstants.kTeleDriveMaxSpeedMetersPerSecond;
        cmdOmega = slT * OIConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond;

        // 7-2-1 Heading hold：旋轉搖桿在死區內 → 自動修正車頭方向（對應 SwerveJoystickCmd 4-4）
        holdOmegaRadPerSec = applyHeadingHold(cmdOmega, rawTurningIsZero);

        // 7-3 Field-centric：搖桿向量轉 +駕駛視角，變成場地座標（robot-centric 不轉）
        // * kDriverForwardHeadingDeg = 0 時 cos = 1、sin = 0，跟舊版完全相同
        double vx = cmdVx;
        double vy = cmdVy;
        if (fieldOriented) {
            vx = cmdVx * kDriverForwardCos - cmdVy * kDriverForwardSin;
            vy = cmdVx * kDriverForwardSin + cmdVy * kDriverForwardCos;
        }

        // 7-4 輸出到底盤（SwerveJoystickCmd 傳 clamp 過的 dt，做邊轉邊走補償）
        drive(vx, vy, holdOmegaRadPerSec, fieldOriented, AutoMath.clampDtSec(dtSec));
    }

    private static double applyDeadband(double value) {
        return Math.abs(value) > OIConstants.kDeadband ? value : 0.0;
    }

    private void createLimiters() {
        translationLimiter.reset();
        resetHeadingHold();   // * 對應 SwerveJoystickCmd.initialize()
    }

    // =====================================================================
    // 7-5 Heading hold（照抄 SwerveJoystickCmd 7. applyHeadingHold）
    // ! SwerveJoystickCmd 的 heading hold 改了，這裡要一起改
    // =====================================================================

    /** 對應 resetHeadingHold()：清掉鎖定目標，等下一次放開搖桿重新抓 */
    private void resetHeadingHold() {
        holdingHeading = false;
        releaseStartSec = simTimeSec;
    }

    /**
     * @param turningSpeedRadPerSec 搖桿換算的旋轉速度（不經限制器），單位 rad/s
     * @param turnStickReleased     旋轉搖桿是否在死區內
     * @return 送給 drive() 的旋轉速度，單位 rad/s
     */
    private double applyHeadingHold(double turningSpeedRadPerSec, boolean turnStickReleased) {
        double headingRad = getRobotHeadingRad();

        // 7-5-1 關閉，或駕駛正在轉：不鎖，照搖桿輸出
        if (!headingHoldEnabled || !turnStickReleased) {
            holdingHeading = false;
            holdTargetRad = headingRad;
            releaseStartSec = simTimeSec;
            return turningSpeedRadPerSec;
        }

        // 7-5-2 剛放開：等延遲時間，期間目標一直跟著目前朝向
        if (!holdingHeading) {
            holdTargetRad = headingRad;
            if (simTimeSec - releaseStartSec < holdGains.delaySec) return turningSpeedRadPerSec;
            holdingHeading = true;
        }

        // 7-5-3 鎖住：P 控制，誤差小於容許值不修正
        double errorRad = angleWrap(holdTargetRad - headingRad);
        if (Math.abs(errorRad) < holdGains.toleranceRad) return 0.0;
        double maxOmega = holdGains.maxOmegaRadPerSec;
        return Math.max(-maxOmega, Math.min(maxOmega, holdGains.kP * errorRad));
    }

    // =====================================================================
    // 8. AUTO 模式（對應 Swerve_PoseAuto 每圈流程，計畫 1-5 / 2-2）
    // =====================================================================

    /** 網頁的 AUTO 指令 */
    private void autoCommand(String cmd, String v) {
        if (cmd == null) return;
        double val = 0.0;
        if (v != null) {
            try {
                val = Double.parseDouble(v);
            } catch (NumberFormatException e) {
                val = 0.0;
            }
        }
        switch (cmd) {
            case "mode": setAutoMode(val != 0); break;
            case "demo":
                demoIndex = (int) clamp(Math.round(val), 0, kDemoNames.length - 1);
                resetAuto();
                break;
            case "start": startAuto(); break;
            case "stop":
                if (isAutoRunning()) {
                    autoState = AutoState.STOPPED;
                    autoMessage = "使用者按 Stop";
                }
                stopAllModules();
                break;
            case "reset": resetAuto(); break;
            case "push": pushRobot(val >= 0 ? 1.0 : -1.0); break;
            default: break;
        }
    }

    private void setAutoMode(boolean on) {
        if (on == autoMode) return;
        autoMode = on;
        stopAllModules();
        if (on) {
            resetAuto();
        } else {
            autoState = AutoState.IDLE;
            autoMessage = "";
            createLimiters();
        }
    }

    private boolean isAutoRunning() {
        return autoState == AutoState.RUNNING || autoState == AutoState.ACTION;
    }

    /** Reset：重建路徑、車子放回起點，等 Start */
    private void resetAuto() {
        rebuildPath();
        placeRobotAtStart();
        stopAllModules();
        autoState = AutoState.IDLE;
        segIndex = 0;
        actionsRun = 0;
        autoElapsedSec = 0.0;
        segElapsedSec = 0.0;
        resetSegmentStats();
        // * 路徑建立失敗時保留 rebuildPath() 寫的錯誤訊息
        if (!segments.isEmpty()) autoMessage = "已放回起點，按 Start 開始";
    }

    /** Start：一律從第一段重新開始（對應 init 建路徑 + start 後 resetOdometry(起點)） */
    private void startAuto() {
        // 8-1 用目前調參值重建路徑（曲線速度表），車子放回起點
        rebuildPath();
        if (segments.isEmpty()) {
            autoState = AutoState.ABORTED;
            return;
        }
        placeRobotAtStart();

        // 8-2 控制器重新建立：上一次跑到一半留下的「上次速度」不帶進新的一次
        driveToPose = new DriveToPoseController(autoGains);
        curveFollower = new CurveFollower(autoGains);
        watchdog.reset();

        segIndex = 0;
        actionsRun = 0;
        autoElapsedSec = 0.0;
        autoMessage = "";
        beginSegment();
        autoState = AutoState.RUNNING;
    }

    /**
     * 對應 resetOdometry(起點)：把「真的車子」搬到起點，陀螺儀與 Pinpoint 位置一起設成起點
     * * 輪子轉向狀態一起重設（實車開場時輪子方向不一定，這裡固定從 0° 開始，結果才可重現）
     */
    private void placeRobotAtStart() {
        poseX = autoStartPose.getX();
        poseY = autoStartPose.getY();
        trueHeadingRad = angleWrap(autoStartPose.getHeading());
        gyroZeroRad = gyroRawRad - trueHeadingRad;
        trueMinusGyroAtResetRad = trueHeadingRad - getGyroHeadingRad();
        odomX = poseX;
        odomY = poseY;
        odomHeadingRad = getGyroHeadingRad();
        PodConfig[] pods = DriveConstants.kAllPods;
        for (int i = 0; i < 4; i++) modules[i] = new SimModule(pods[i], faults[i]);
        actualRobotSpeeds = new ChassisSpeeds();
        actualFieldVx = 0.0;
        actualFieldVy = 0.0;
    }

    /** 換到 segIndex 這一段：設目標 */
    private void beginSegment() {
        PathSegment seg = segments.get(segIndex);
        if (seg.isCurve()) {
            curveFollower.setPath(seg.curve, seg.targetPose.getHeading(), seg.maxSpeedMps);
        } else {
            driveToPose.setTarget(seg.targetPose, seg.maxSpeedMps, false);
        }
        segElapsedSec = 0.0;
        resetSegmentStats();
    }

    private void resetSegmentStats() {
        segMaxActualSpeedMps = 0.0;
        segMaxCmdSpeedMps = 0.0;
        lastAutoSpeeds = FieldSpeeds.zero();
    }

    /** 每圈：規則 C 檢查 → 算速度 → drive() → 到點換段 */
    private void autoLoop(double dt) {
        // 8-3 規則 C：Pinpoint 連續 N 圈不是 READY → 停車、Auto 結束
        // * 跑路徑與動作等待時都檢查、整場不 reset（對應 Swerve_PoseAuto.checkPinpoint()）
        if (isAutoRunning()) {
            autoElapsedSec += dt;
            if (watchdog.update(isPinpointReady())) {
                autoState = AutoState.ABORTED;
                autoMessage = "Pinpoint 掉線：狀態 = " + getPinpointStatus() + "，Auto 已停止";
            }
        }

        switch (autoState) {
            case RUNNING:
                runSegment(dt);
                break;
            case ACTION:
                // 8-4 做動作：停車等 kFakeActionSec，再換下一段
                stopAllModules();
                actionTimerSec += dt;
                if (actionTimerSec >= kFakeActionSec) {
                    segIndex++;
                    if (segIndex >= segments.size()) {
                        segIndex = segments.size() - 1;
                        autoState = AutoState.DONE;
                        autoMessage = String.format(Locale.US, "全部 %d 段完成（%.1f s）",
                                segments.size(), autoElapsedSec);
                    } else {
                        beginSegment();
                        autoState = AutoState.RUNNING;
                    }
                }
                break;
            default:
                // 8-5 IDLE / DONE / STOPPED / ABORTED：stopModules()
                stopAllModules();
                break;
        }
    }

    /** 跑目前這段一圈 */
    private void runSegment(double dt) {
        PathSegment seg = segments.get(segIndex);
        segElapsedSec += dt;

        // 8-6 控制器算場地速度（位置 / 朝向用假 Pinpoint 讀值）
        // * dt 先 clamp 到 [0, kMaxControlDtSec]，對應 Command execute() 3-5：
        // * 控制器與 drive() 的邊轉邊走補償用同一個值；段計時與物理模擬仍用原始 dt
        double dtSec = AutoMath.clampDtSec(dt);
        Pose2d pose = getOdometryPose();
        FieldSpeeds speeds = seg.isCurve()
                ? curveFollower.calculate(pose, dtSec)
                : driveToPose.calculate(pose, dtSec);
        lastAutoSpeeds = speeds;

        // 8-7 規則 B：swerve.drive(vx, vy, omega, true, dtSec)
        drive(speeds.vxMps, speeds.vyMps, speeds.omegaRadPerSec, true, dtSec);

        // 8-8 統計：這段最快速度（控制器輸出 / 物理模擬實際）
        segMaxCmdSpeedMps = Math.max(segMaxCmdSpeedMps, speeds.getSpeedMps());
        segMaxActualSpeedMps = Math.max(segMaxActualSpeedMps, Math.hypot(actualFieldVx, actualFieldVy));

        // 8-9 到點 → stopModules() → 做動作（PathBuilder.then 掛的 Runnable）
        boolean arrived = seg.isCurve() ? curveFollower.atTarget() : driveToPose.atTarget();
        if (arrived) {
            stopAllModules();
            if (seg.action != null) seg.action.run();
            actionTimerSec = 0.0;
            autoState = AutoState.ACTION;
        }
    }

    /** 對應 SwerveSubsystem.stopModules()（另外清掉畫面用的中間值） */
    private void stopAllModules() {
        for (int i = 0; i < 4; i++) {
            SimModule m = modules[i];
            if (m == null) continue;
            m.stop();
            m.active = false;
            m.cosFactor = 0.0;
            m.preClampPower = 0.0;
            rawStates[i] = new SwerveModuleState(0.0, new Rotation2d(m.measuredRad));
            normStates[i] = rawStates[i];
        }
        robotSpeeds = new ChassisSpeeds();
        normalizeScale = 1.0;
        driveScale = 1.0;
        driveVx = driveVy = driveOmega = 0.0;
        cmdVx = cmdVy = cmdOmega = 0.0;
        driveDtSec = 0.0;
        lastAutoSpeeds = FieldSpeeds.zero();
    }

    /** 往機器人左方（dir = +1）或右方（dir = −1）推 kPushMeters */
    private void pushRobot(double dir) {
        // 8-10 真的車子：機器人座標 (0, ±d) 轉真實朝向
        double d = kPushMeters * dir;
        poseX += -Math.sin(trueHeadingRad) * d;
        poseY += Math.cos(trueHeadingRad) * d;
        // 8-11 Pinpoint 的 pod 會量到這段位移（用它自己的朝向轉場地座標）；掉線時量不到
        if (!pinpointDropout) {
            odomX += -Math.sin(odomHeadingRad) * d;
            odomY += Math.cos(odomHeadingRad) * d;
        }
        autoMessage = String.format(Locale.US, "車子被往%s推 %.0f cm", dir > 0 ? "左" : "右", kPushMeters * 100);
    }

    /** 對應 SwerveSubsystem.isPinpointReady() */
    private boolean isPinpointReady() {
        return !gyroMissing && !pinpointDropout;
    }

    /** 對應 SwerveSubsystem.getPinpointStatus() */
    private String getPinpointStatus() {
        if (gyroMissing) return "NOT_USED(NONE)";
        if (pinpointDropout) return "FAULT_NO_PODS_DETECTED";
        return "READY";
    }

    /** 對應 SwerveSubsystem.getPose()：假 Pinpoint 位置 (m) + 朝向 (rad) */
    private Pose2d getOdometryPose() {
        return new Pose2d(odomX, odomY, odomHeadingRad);
    }

    /** 目前這段實際在用的 DriveToPoseController（曲線段 = CurveFollower 內含的那個） */
    private DriveToPoseController activeDriveToPose() {
        PathSegment seg = currentSegment();
        return (seg != null && seg.isCurve()) ? curveFollower.getDriveToPose() : driveToPose;
    }

    private PathSegment currentSegment() {
        if (segments.isEmpty()) return null;
        return segments.get((int) clamp(segIndex, 0, segments.size() - 1));
    }

    // =====================================================================
    // 9. 示範路徑（PathBuilder，Pedro 座標：英寸 / deg，逆時針為正，heading 0 = +x）
    // =====================================================================

    // * 1 m = 39.3701 in：示範路徑用公尺好讀，寫成英寸只是因為 PathBuilder 吃 Pedro 單位
    private static final double kOneMeterInches = 39.3701;

    // * 模擬器起點（場地座標，原點 = 場地中心）：最下排、中線右邊那格的中心，車頭朝 +x
    // * 一格 24 in → 格子中心在 ±12 / ±36 / ±60 in；TeleOp 重設與所有示範路徑都從這裡出發
    private static final double kSimStartXInches = -60.0;  // 單位 in
    private static final double kSimStartYInches = -12.0;  // 單位 in

    private static final String[] kDemoNames = {
            "A. 驗證 5：前 1 m → 左 1 m → 原地轉 90° → 邊走邊轉 → 180° → −170° → 正方形回起點",
            "B. 朝向跨 ±180°：170° → −170°、0° → 179°、179° → −179°",
            "C. S 形曲線（2 個控制點）+ 3 個控制點的曲線回起點",
            "D. 速度上限：0.3 m/s vs 0.8 m/s",
            "E. 驗證 5 路線，速度用 AutoConstants 預設值（看最快能多快）",
    };

    /** 依 demoIndex 重建路徑（用目前的 AutoGains 算曲線速度表） */
    private void rebuildPath() {
        try {
            PathBuilder b = buildDemo(demoIndex);
            autoStartPose = b.getStartPose();
            segments = b.build();
            // * 每段到點後的假動作：計數，示範 PathBuilder.then() 的 Runnable 會被呼叫
            for (PathSegment seg : segments) {
                if (seg.action == null) seg.action = this::fakeAction;
            }
        } catch (IllegalArgumentException | IllegalStateException e) {
            segments = Collections.emptyList();
            autoMessage = "路徑建立失敗：" + e.getMessage();
        }
        pathVersion++;
        pathJson = buildPathJson();
    }

    private void fakeAction() {
        actionsRun++;
    }

    private PathBuilder buildDemo(int idx) {
        double m = kOneMeterInches;
        // * 示範路徑都寫成「相對起點」，x0 / y0 把它搬到場上的起點
        double x0 = kSimStartXInches, y0 = kSimStartYInches;
        switch (idx) {
            case 1:
                // 9-1 朝向跨 ±180°（位置不動，只看朝向）
                return new PathBuilder(x0, y0, 0, autoGains)
                        .line(x0, y0, 170, 0.5)            // 原地轉到 170°
                        .line(x0, y0, -170, 0.5)           // 170° → −170°：要走 20° 短邊
                        .line(x0, y0, 0, 0.5)              // 回 0°
                        .line(x0, y0, 179, 0.5)            // 0° → 179°：不可半路反轉
                        .line(x0, y0, -179, 0.5);          // 179° → −179°：跨 ±180° 只轉 2°
            case 2:
                // 9-2 曲線：S 形（2 個控制點）→ 3 個控制點繞回起點
                return new PathBuilder(x0, y0, 0, autoGains)
                        .curve(new double[][]{{x0 + 1.2 * m, y0}, {x0, y0 + 1.0 * m}}, x0 + 1.2 * m, y0 + 1.0 * m, 90, 0.8)
                        .curve(new double[][]{{x0 + 1.8 * m, y0 + 1.0 * m}, {x0 + 1.8 * m, y0 - 0.4 * m}, {x0 + 0.4 * m, y0 - 0.5 * m}},
                                x0, y0, 0, 0.6);
            case 3:
                // 9-3 速度上限：同一段距離，0.3 / 0.8 m/s 交替
                return new PathBuilder(x0, y0, 0, autoGains)
                        .line(x0 + 1.2 * m, y0, 0, 0.3)
                        .line(x0, y0, 0, 0.8)
                        .line(x0 + 1.2 * m, y0, 0, 0.8)
                        .line(x0, y0, 0, 0.3);
            case 4:
                // 9-5 跟 A 同一條路線，但 line() 不帶速度 = kDefaultSegmentSpeedMps
                return new PathBuilder(x0, y0, 0, autoGains)
                        .line(x0 + m, y0, 0)
                        .line(x0 + m, y0 + m, 0)
                        .line(x0 + m, y0 + m, 90)
                        .line(x0, y0 + m, 0)
                        .line(x0, y0 + m, 180)
                        .line(x0, y0 + m, -170)
                        .line(x0, y0, 0);
            case 0:
            default:
                // 9-4 計畫驗證 5：實車點對點的同一條路線
                return new PathBuilder(x0, y0, 0, autoGains)
                        .line(x0 + m, y0, 0, 0.8)              // 往前 1 m
                        .line(x0 + m, y0 + m, 0, 0.8)              // 往左 1 m
                        .line(x0 + m, y0 + m, 90, 0.8)             // 原地轉 90°
                        .line(x0, y0 + m, 0, 0.6)              // 邊走邊轉：往後 1 m，車頭 90° → 0°
                        .line(x0, y0 + m, 180, 0.8)            // 原地轉到 180°
                        .line(x0, y0 + m, -170, 0.8)           // 180° → −170°（跨 ±180° 短邊 10°）
                        .line(x0, y0, 0, 0.6);             // 正方形最後一邊回起點，車頭轉回 0°
        }
    }

    // =====================================================================
    // 10. 底盤輸出（照抄 SwerveSubsystem.drive / setModuleStates）
    // =====================================================================

    private void drive(double vxMps, double vyMps, double omegaRadPerSec, boolean fieldRel, double dtSec) {
        driveVx = vxMps;
        driveVy = vyMps;
        driveOmega = omegaRadPerSec;
        driveDtSec = dtSec;

        // 10-1 field-centric 轉機器人座標（真實 ChassisSpeeds）
        // * 用「這圈中間的朝向」heading + ω × dt / 2（dt = 0 時就是目前朝向，TeleOp 跟舊版相同）
        if (fieldRel) {
            double midHeadingRad = getRobotHeadingRad() + omegaRadPerSec * dtSec / 2.0;
            robotSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                    vxMps, vyMps, omegaRadPerSec, new Rotation2d(midHeadingRad));
        } else {
            robotSpeeds = new ChassisSpeeds(vxMps, vyMps, omegaRadPerSec);
        }

        // 10-2 逆運動學（真實 kDriveKinematics）
        SwerveModuleState[] states = DriveConstants.kDriveKinematics.toSwerveModuleStates(robotSpeeds);
        setModuleStates(states);
    }

    private void setModuleStates(SwerveModuleState[] states) {
        double maxBefore = 0;
        for (int i = 0; i < 4; i++) {
            rawStates[i] = copy(states[i]);
            maxBefore = Math.max(maxBefore, Math.abs(states[i].speedMetersPerSecond));
        }

        // 10-3 用「目前電壓下的可達速度」normalize（真實 SwerveDriveKinematics.normalizeWheelSpeeds）
        // ! 先縮再補償：之後每輪功率一定 ≤ 1，不會單輪被 clamp 讓合力方向歪掉
        compVolts = isVoltageCompensationEnabled() ? simBatteryVolts : DriveConstants.kNominalVoltageVolts;
        achievableMps = computeAchievableSpeedMps(compVolts);
        SwerveDriveKinematics.normalizeWheelSpeeds(states, achievableMps);
        double maxAfter = 0;
        for (int i = 0; i < 4; i++) {
            normStates[i] = copy(states[i]);
            maxAfter = Math.max(maxAfter, Math.abs(states[i].speedMetersPerSecond));
        }
        normalizeScale = maxBefore > 1e-9 ? maxAfter / maxBefore : 1.0;

        // 10-4 每顆模組先讀角度（對應 periodic() 的 update()，讀角度用「假編碼器」，含故障）
        for (int i = 0; i < 4; i++) {
            modules[i].measuredRad = modules[i].readEncoder(random);
        }

        // 10-5 四輪平均 |cos(輪向誤差)|（對應 SwerveSubsystem.computeAverageAlignmentCos）
        double sum = 0.0;
        int count = 0;
        for (int i = 0; i < 4; i++) {
            if (Math.abs(states[i].speedMetersPerSecond) < ModuleConstants.kMinDriveSpeedMps) continue;
            sum += Math.abs(Math.cos(angleWrap(states[i].angle.getRadians() - modules[i].measuredRad)));
            count++;
        }
        driveScale = count == 0 ? 1.0 : sum / count;

        // 10-6 每顆模組 setDesiredState(state, 補償電壓, 平均 cos)
        for (int i = 0; i < 4; i++) {
            modules[i].setDesiredState(states[i], compVolts, driveScale);
        }
    }

    /**
     * 對應 SwerveSubsystem.computeAchievableSpeedMps：功率 1.0 時 kS + kV × v = 電壓 / 標稱電壓 → 解 v
     * ! 電壓極低時可能 ≤ 0，至少當成 kMinAchievableSpeedMps
     */
    private static double computeAchievableSpeedMps(double volts) {
        double mps = (volts / DriveConstants.kNominalVoltageVolts - DriveConstants.kDriveKsPower)
                / DriveConstants.kDriveKvPowerPerMps;
        if (!(mps > DriveConstants.kMinAchievableSpeedMps)) {
            return DriveConstants.kMinAchievableSpeedMps;
        }
        return mps;
    }

    /** 對應 Swerve_TeleOp / Swerve_PoseAuto 各自的電壓補償設定：AUTO 模式用 Auto 的值，搖桿模式用 TeleOp 的值 */
    private boolean isVoltageCompensationEnabled() {
        return autoMode ? DriveConstants.kAutoVoltageCompensation : DriveConstants.kTeleOpVoltageCompensation;
    }

    // =====================================================================
    // 11. 物理模擬（假的機器人 + 假 Pinpoint）
    // =====================================================================

    /**
     * 伺服 power → 轉速比例（0 ~ 1，乘上最高轉速才是 rad/s）
     *   |power| ≤ 死區 → 0；超過後線性：(|power| − 死區) / (1 − 死區)，power 1.0 時 = 1
     */
    static double servoOmegaFromPower(double power, double deadbandPower) {
        double magnitude = Math.max(0.0, Math.abs(power) - deadbandPower) / (1.0 - deadbandPower);
        return Math.signum(power) * magnitude;
    }

    private void stepPhysics(double dt) {
        // 11-1 每顆模組的硬體動作（含故障），放到它「實際安裝的位置」
        SwerveModuleState[] actual = new SwerveModuleState[4];
        for (int i = 0; i < 4; i++) {
            SimModule m = modules[i];
            m.stepHardware(dt, servoMaxRadPerSec, servoDeadbandPower, simBatteryVolts);
            // * 指令 = 正常伺服（有死區、沒故障）該有的轉速，RMS 只反映故障造成的差異
            m.cmdServoOmegaRadPerSec = servoOmegaFromPower(m.lastTurnPower, servoDeadbandPower) * servoMaxRadPerSec;
            actual[physicalIndex[i]] = new SwerveModuleState(
                    m.wheelSpeedMps, new Rotation2d(m.trueAngleRad));
        }

        // 11-2 正運動學（最小平方）算出機器人實際速度
        // * 四輪方向互相矛盾時，算出來的是「平均」結果，矛盾的部分就是打滑
        actualRobotSpeeds = DriveConstants.kDriveKinematics.toChassisSpeeds(actual);

        // 11-3 打滑量：實際輪速向量 − 剛體運動應有的輪速向量
        SwerveModuleState[] rigid = DriveConstants.kDriveKinematics.toSwerveModuleStates(actualRobotSpeeds);
        for (int p = 0; p < 4; p++) {
            double ax = actual[p].speedMetersPerSecond * actual[p].angle.getCos();
            double ay = actual[p].speedMetersPerSecond * actual[p].angle.getSin();
            double rx = rigid[p].speedMetersPerSecond * rigid[p].angle.getCos();
            double ry = rigid[p].speedMetersPerSecond * rigid[p].angle.getSin();
            slipMps[p] = Math.hypot(ax - rx, ay - ry);
        }

        // 11-4 積分位置與朝向
        double omega = actualRobotSpeeds.omegaRadiansPerSecond;
        double avx = actualRobotSpeeds.vxMetersPerSecond;
        double avy = actualRobotSpeeds.vyMetersPerSecond;
        double mid = trueHeadingRad + omega * dt / 2;
        actualFieldVx = avx * Math.cos(mid) - avy * Math.sin(mid);
        actualFieldVy = avx * Math.sin(mid) + avy * Math.cos(mid);
        poseX += actualFieldVx * dt;
        poseY += actualFieldVy * dt;
        trueHeadingRad = angleWrap(trueHeadingRad + omega * dt);

        // 11-5 陀螺儀（可能反向 / 漂移）
        gyroRawRad = angleWrap(gyroRawRad + (gyroReversed ? -omega : omega) * dt
                + Math.toRadians(gyroDriftDegPerSec) * dt);

        // 11-6 假 Pinpoint：pod 量到的機器人座標位移 × 程式讀到的朝向（中間值）積分
        // ! 掉線時位置 / 朝向凍結（實車讀到的是舊值）
        if (!pinpointDropout) {
            double gyroAfterRad = getGyroHeadingRad();
            double odomMidRad = odomHeadingRad + angleWrap(gyroAfterRad - odomHeadingRad) / 2;
            odomX += (avx * Math.cos(odomMidRad) - avy * Math.sin(odomMidRad)) * dt;
            odomY += (avx * Math.sin(odomMidRad) + avy * Math.cos(odomMidRad)) * dt;
            odomHeadingRad = gyroAfterRad;
        }
    }

    // =====================================================================
    // 12. 自動檢查
    // =====================================================================

    /** 12-1 正運動學驗算：目標輪子狀態推回去，要等於 normalize 縮放後的指令速度 */
    private double fkErrorMps() {
        ChassisSpeeds back = DriveConstants.kDriveKinematics.toChassisSpeeds(normStates);
        double ex = back.vxMetersPerSecond - robotSpeeds.vxMetersPerSecond * normalizeScale;
        double ey = back.vyMetersPerSecond - robotSpeeds.vyMetersPerSecond * normalizeScale;
        double ew = (back.omegaRadiansPerSecond - robotSpeeds.omegaRadiansPerSecond * normalizeScale)
                * DriveConstants.kDriveBaseRadiusMeters;
        return Math.sqrt(ex * ex + ey * ey + ew * ew);
    }

    /** 12-2 輪子沒超過「目前電壓下的可達速度」（normalize 的上限） */
    private boolean speedsWithinLimit() {
        for (SwerveModuleState s : normStates) {
            if (s != null && Math.abs(s.speedMetersPerSecond) > achievableMps + 1e-6) {
                return false;
            }
        }
        return true;
    }

    /** 12-3 前饋 + 電壓補償後，每輪功率（clamp 前）≤ 1：不會單輪被 clamp 讓方向歪掉（L1） */
    private boolean powersWithinOne() {
        for (SimModule m : modules) {
            if (m.active && Math.abs(m.preClampPower) > 1.0 + 1e-6) {
                return false;
            }
        }
        return true;
    }

    /** 12-4 optimize 後的目標角跟目前讀值差 ≤ 90° */
    private boolean optimizeWithin90() {
        for (SimModule m : modules) {
            if (m.active && Math.abs(angleWrap(m.optAngleRad - m.measuredRad)) > Math.toRadians(90.5)) {
                return false;
            }
        }
        return true;
    }

    /** 12-5 實際移動方向 vs 想要的方向（真實場地座標，deg）；沒在平移時回傳 NaN */
    private double directionErrorDeg() {
        double cmdSpeed = Math.hypot(driveVx, driveVy);
        double actSpeed = Math.hypot(actualFieldVx, actualFieldVy);
        if (cmdSpeed < 0.05 || actSpeed < 0.02) return Double.NaN;
        return Math.toDegrees(angleWrap(Math.atan2(actualFieldVy, actualFieldVx) - intendedDirRad()));
    }

    /**
     * 想要的真實場地方向：
     *   field-centric / AUTO = 送進 drive() 的場地方向 + 重設朝向時的「真實 − 程式」差
     *   robot-centric = 目前真實車頭為前
     */
    private double intendedDirRad() {
        double base = (autoMode || fieldRelative) ? trueMinusGyroAtResetRad : trueHeadingRad;
        return Math.atan2(driveVy, driveVx) + base;
    }

    /** 12-6 實際旋轉方向是否跟指令同向（沒在轉時回傳 0） */
    private int rotationCheck() {
        if (Math.abs(driveOmega) < 0.3) return 0;
        double a = actualRobotSpeeds.omegaRadiansPerSecond;
        if (Math.abs(a) < 0.1) return 2;                  // 幾乎沒轉
        return Math.signum(a) == Math.signum(driveOmega) ? 1 : -1;
    }

    // =====================================================================
    // 13. JSON 輸出
    // =====================================================================

    private String buildJson() {
        StringBuilder sb = new StringBuilder(9000);
        sb.append('{');
        kv(sb, "connected", System.currentTimeMillis() - lastInputMs < 500);
        kv(sb, "simTime", simTimeSec);
        kv(sb, "loopMs", loopDtMs);
        kv(sb, "fieldRelative", fieldRelative);
        sb.append("\"input\":{");
        kv(sb, "lx", inLx); kv(sb, "ly", inLy); kv(sb, "rx", inRx);
        kv(sb, "a", inA); kv(sb, "b", inB); kvLast(sb, "lb", inLb);
        sb.append("},\"hh\":{");
        kv(sb, "enabled", headingHoldEnabled);
        kv(sb, "holding", holdingHeading);
        kv(sb, "targetDeg", Math.toDegrees(holdTargetRad));
        kv(sb, "errDeg", Math.toDegrees(angleWrap(holdTargetRad - getRobotHeadingRad())));
        kv(sb, "kP", holdGains.kP);
        kvLast(sb, "omega", holdOmegaRadPerSec);
        sb.append("},\"stage\":{");
        kv(sb, "x", -inLy); kv(sb, "y", -inLx); kv(sb, "t", -inRx);
        kv(sb, "dbX", dbX); kv(sb, "dbY", dbY); kv(sb, "dbT", dbT);
        kv(sb, "slX", slX); kv(sb, "slY", slY); kv(sb, "slT", slT);
        kv(sb, "vx", cmdVx); kv(sb, "vy", cmdVy); kv(sb, "omega", cmdOmega);
        kv(sb, "fx", driveVx); kv(sb, "fy", driveVy); kv(sb, "fomega", driveOmega);
        kv(sb, "dt", driveDtSec);
        kv(sb, "rvx", robotSpeeds.vxMetersPerSecond);
        kv(sb, "rvy", robotSpeeds.vyMetersPerSecond);
        kv(sb, "romega", robotSpeeds.omegaRadiansPerSecond);
        kv(sb, "compVolts", compVolts);
        kv(sb, "achievable", achievableMps);
        kv(sb, "normScale", normalizeScale);
        kvLast(sb, "driveScale", driveScale);
        sb.append("},\"robot\":{");
        kv(sb, "x", poseX); kv(sb, "y", poseY);
        kv(sb, "headingDeg", Math.toDegrees(trueHeadingRad));
        kv(sb, "gyroDeg", Math.toDegrees(getGyroHeadingRad()));
        kv(sb, "odomX", odomX); kv(sb, "odomY", odomY);
        kv(sb, "odomDeg", Math.toDegrees(odomHeadingRad));
        kv(sb, "intendedDeg", Math.toDegrees(intendedDirRad()));
        kv(sb, "cmdSpeed", Math.hypot(driveVx, driveVy));
        kv(sb, "avx", actualRobotSpeeds.vxMetersPerSecond);
        kv(sb, "avy", actualRobotSpeeds.vyMetersPerSecond);
        kv(sb, "aomega", actualRobotSpeeds.omegaRadiansPerSecond);
        kv(sb, "fvx", actualFieldVx);
        kvLast(sb, "fvy", actualFieldVy);
        sb.append("},\"consts\":{");
        kv(sb, "maxSpeed", DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        kv(sb, "teleSpeed", OIConstants.kTeleDriveMaxSpeedMetersPerSecond);
        kv(sb, "teleOmega", OIConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond);
        kv(sb, "track", DriveConstants.kTrackWidthMeters);
        kv(sb, "base", DriveConstants.kWheelBaseMeters);
        kv(sb, "wheelD", ModuleConstants.kWheelDiameterMeters);
        kv(sb, "ks", DriveConstants.kDriveKsPower);
        kv(sb, "kv", DriveConstants.kDriveKvPowerPerMps);
        kv(sb, "voltComp", isVoltageCompensationEnabled());
        kv(sb, "driverForwardDeg", TeleOpStartConstants.kDriverForwardHeadingDeg);
        kvLast(sb, "deadband", OIConstants.kDeadband);
        sb.append("},\"global\":{");
        kv(sb, "gyroReversed", gyroReversed);
        kv(sb, "gyroDrift", gyroDriftDegPerSec);
        kv(sb, "gyroMissing", gyroMissing);
        kv(sb, "pinpointDropout", pinpointDropout);
        kv(sb, "swap", swapMode);
        kv(sb, "loopMs", loopPeriodMs);
        kv(sb, "batteryVolts", simBatteryVolts);
        kv(sb, "servoDeadband", servoDeadbandPower);
        kvLast(sb, "servoSpeed", servoMaxRadPerSec);
        sb.append("},\"checks\":{");
        kv(sb, "fkErr", fkErrorMps());
        kv(sb, "speedOk", speedsWithinLimit());
        kv(sb, "powerOk", powersWithinOne());
        kv(sb, "optOk", optimizeWithin90());
        kv(sb, "rot", rotationCheck());
        kvLast(sb, "dirErrDeg", directionErrorDeg());
        sb.append("},");
        appendAutoJson(sb);
        sb.append(",\"modules\":[");
        for (int i = 0; i < 4; i++) {
            SimModule m = modules[i];
            Fault f = faults[i];
            if (i > 0) sb.append(',');
            sb.append('{');
            sb.append("\"name\":\"").append(m.name).append("\",");
            kv(sb, "pos", physicalIndex[i]);
            kv(sb, "rawSpeed", rawStates[i] == null ? 0 : rawStates[i].speedMetersPerSecond);
            kv(sb, "rawAngleDeg", rawStates[i] == null ? 0 : rawStates[i].angle.getDegrees());
            kv(sb, "normSpeed", normStates[i] == null ? 0 : normStates[i].speedMetersPerSecond);
            kv(sb, "optAngleDeg", Math.toDegrees(m.optAngleRad));
            kv(sb, "optPower", m.optPower);
            kv(sb, "measDeg", Math.toDegrees(m.measuredRad));
            kv(sb, "trueDeg", Math.toDegrees(m.trueAngleRad));
            kv(sb, "errDeg", Math.toDegrees(angleWrap(m.optAngleRad - m.measuredRad)));
            kv(sb, "cos", m.cosFactor);
            kv(sb, "drive", m.lastDrivePower);
            kv(sb, "turn", m.lastTurnPower);
            kv(sb, "wheelSpeed", m.wheelSpeedMps);
            kv(sb, "targetMps", m.targetMps);
            kv(sb, "servoOmegaDeg", Math.toDegrees(m.servoOmegaRadPerSec));
            kv(sb, "servoCmdOmegaDeg", Math.toDegrees(m.cmdServoOmegaRadPerSec));
            kv(sb, "slip", slipMps[physicalIndex[i]]);
            kv(sb, "active", m.active);
            // 故障設定（網頁同步顯示用）
            kv(sb, "driveReversed", f.driveReversed);
            kv(sb, "servoReversed", f.servoReversed);
            kv(sb, "encoderReversed", f.encoderReversed);
            kv(sb, "offsetErrDeg", f.offsetErrDeg);
            kv(sb, "voltsErrPct", f.voltsErrPct);
            kv(sb, "stiction", f.stiction);
            kv(sb, "servoScale", f.servoScale);
            kv(sb, "driveScale", f.driveScale);
            kv(sb, "noiseDeg", f.noiseDeg);
            kvLast(sb, "encoderDead", f.encoderDead);
            sb.append('}');
        }
        sb.append("]}");
        return sb.toString();
    }

    // ---------------------------------------------------------------------
    // 13-1 v-t 圖紀錄
    // ---------------------------------------------------------------------

    /** 記一筆 v-t（每圈 loop 結束時呼叫，順序 = 程式裡的 FL, FR, BL, BR） */
    private void recordVt() {
        double[] r = vtBuf[vtHead];
        r[0] = simTimeSec;
        for (int i = 0; i < 4; i++) {
            SimModule m = modules[i];
            r[1 + i * 4] = m.targetMps;
            r[2 + i * 4] = m.wheelSpeedMps;
            r[3 + i * 4] = Math.toDegrees(m.cmdServoOmegaRadPerSec);
            r[4 + i * 4] = Math.toDegrees(m.servoOmegaRadPerSec);
        }
        vtHead = (vtHead + 1) % kVtCapacity;
        vtCount = Math.min(vtCount + 1, kVtCapacity);
    }

    /** 回傳時間 > since 的紀錄：{"t":現在時間,"rows":[[...],...]} */
    private String buildVtJson(double since) {
        StringBuilder sb = new StringBuilder(4096);
        sb.append("{\"t\":").append(fmt(simTimeSec)).append(",\"rows\":[");
        boolean first = true;
        int start = (vtHead - vtCount + kVtCapacity) % kVtCapacity;
        for (int k = 0; k < vtCount; k++) {
            double[] r = vtBuf[(start + k) % kVtCapacity];
            if (r[0] <= since) continue;
            if (!first) sb.append(',');
            first = false;
            sb.append('[');
            for (int j = 0; j < kVtWidth; j++) {
                if (j > 0) sb.append(',');
                sb.append(fmt(r[j]));
            }
            sb.append(']');
        }
        sb.append("]}");
        return sb.toString();
    }

    /** 數字轉字串（4 位小數，NaN / 無限大寫成 0，JSON 才合法） */
    private static String fmt(double v) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return "0";
        return String.format(java.util.Locale.ROOT, "%.4f", v);
    }

    /** AUTO 面板資料（每圈） */
    private void appendAutoJson(StringBuilder sb) {
        sb.append("\"auto\":{");
        kv(sb, "mode", autoMode);
        kvStr(sb, "state", autoState.name());
        kvStr(sb, "message", autoMessage);
        kv(sb, "demo", demoIndex);
        sb.append("\"demos\":[");
        for (int i = 0; i < kDemoNames.length; i++) {
            if (i > 0) sb.append(',');
            sb.append('"').append(jsonEscape(kDemoNames[i])).append('"');
        }
        sb.append("],");
        kv(sb, "pathVersion", pathVersion);
        kv(sb, "segIndex", segIndex);
        kv(sb, "segCount", segments.size());
        kv(sb, "actionsRun", actionsRun);
        kv(sb, "actionTimer", actionTimerSec);
        kv(sb, "elapsed", autoElapsedSec);
        kv(sb, "segElapsed", segElapsedSec);

        // 13-1 目前這段
        PathSegment seg = currentSegment();
        DriveToPoseController dtp = activeDriveToPose();
        HeadingController hc = dtp.getHeadingController();
        if (seg != null) {
            kvStr(sb, "segLabel", seg.label);
            kvStr(sb, "segType", seg.type.name());
            kv(sb, "segLimit", seg.maxSpeedMps);
            kv(sb, "tx", seg.targetPose.getX());
            kv(sb, "ty", seg.targetPose.getY());
            kv(sb, "tDeg", Math.toDegrees(seg.targetPose.getHeading()));
            kv(sb, "distErrCm", Math.hypot(seg.targetPose.getX() - odomX, seg.targetPose.getY() - odomY) * 100);
        }
        boolean hcOn = hc.isStarted();
        kv(sb, "headingErrDeg", hcOn ? Math.toDegrees(hc.getErrorRad()) : Double.NaN);
        kv(sb, "setpointLagDeg", hcOn ? Math.toDegrees(hc.getSetpointRad() - hc.getContinuousHeadingRad()) : Double.NaN);
        kv(sb, "setpointVelDeg", hcOn ? Math.toDegrees(hc.getSetpointVelocityRadPerSec()) : Double.NaN);
        kv(sb, "settleSec", dtp.getSettleSec());
        kv(sb, "endSec", dtp.getEndSec());
        kv(sb, "endTimedOut", !dtp.isSettled() && dtp.isEndTimedOut());
        // 13-1-1 段逾時（被擋住保護）：曲線段看 CurveFollower 整段的計時
        boolean segIsCurve = seg != null && seg.isCurve();
        kv(sb, "segTimerSec", segIsCurve ? curveFollower.getSegmentSec() : dtp.getSegmentSec());
        kv(sb, "segTimeoutSec", segIsCurve ? curveFollower.getSegmentTimeoutSec() : dtp.getSegmentTimeoutSec());
        kv(sb, "segTimedOut", segIsCurve ? curveFollower.isSegmentTimedOut() : dtp.isSegmentTimedOut());
        kv(sb, "cmdSpeed", lastAutoSpeeds.getSpeedMps());
        kv(sb, "cmdOmegaDeg", Math.toDegrees(lastAutoSpeeds.omegaRadPerSec));
        kv(sb, "actualSpeed", Math.hypot(actualFieldVx, actualFieldVy));
        kv(sb, "segMaxActual", segMaxActualSpeedMps);
        kv(sb, "segMaxCmd", segMaxCmdSpeedMps);

        // 13-2 曲線段：進度、偏離、最近點
        boolean curve = seg != null && seg.isCurve() && curveFollower.getCurve() == seg.curve;
        kv(sb, "isCurve", curve);
        if (curve) {
            BezierCurve c = seg.curve;
            double sMeters = curveFollower.getProgressMeters();
            double[] p = c.getPointMeters(sMeters);
            kv(sb, "curveS", sMeters);
            kv(sb, "curveLen", c.getLengthMeters());
            kv(sb, "curveVmax", c.getMaxSpeedMps(sMeters));
            kv(sb, "crossTrackCm", curveFollower.getCrossTrackErrorMeters() * 100);
            kv(sb, "handedOff", curveFollower.isHandedOff());
            kv(sb, "cx", p[0]);
            kv(sb, "cy", p[1]);
        }

        // 13-3 Pinpoint 健康檢查（規則 C）
        kv(sb, "pinReady", isPinpointReady());
        kvStr(sb, "pinStatus", getPinpointStatus());
        kv(sb, "wdBad", watchdog.getBadCount());
        kv(sb, "wdFaulted", watchdog.isFaulted());
        kv(sb, "wdSamples", AutoConstants.kPinpointFaultSamples);

        // 13-4 調參值
        sb.append("\"gains\":{");
        kv(sb, "kPTranslation", autoGains.kPTranslation);
        kv(sb, "kPTheta", autoGains.kPTheta);
        kv(sb, "kFThetaRadPerSec", autoGains.kFThetaRadPerSec);
        kv(sb, "pathEndTimeoutSec", autoGains.pathEndTimeoutSec);
        kv(sb, "maxDecelMps2", autoGains.maxDecelMps2);
        kv(sb, "kPCrossTrack", autoGains.kPCrossTrack);
        kv(sb, "maxLateralAccelMps2", autoGains.maxLateralAccelMps2);
        kv(sb, "maxAccelMps2", autoGains.maxAccelMps2);
        kv(sb, "posTolCm", autoGains.positionToleranceMeters * 100);
        kv(sb, "headTolDeg", Math.toDegrees(autoGains.headingToleranceRad));
        kv(sb, "posDeadbandCm", autoGains.positionDeadbandMeters * 100);
        kv(sb, "headDeadbandDeg", Math.toDegrees(autoGains.headingDeadbandRad));
        kvLast(sb, "settleTimeSec", autoGains.settleTimeSec);
        sb.append('}');
        sb.append('}');
    }

    /** 路徑幾何（只在重建時算一次）：起點、每段終點、曲線取樣點與速度表 */
    private String buildPathJson() {
        StringBuilder sb = new StringBuilder(20000);
        sb.append('{');
        kv(sb, "version", pathVersion);
        kv(sb, "demo", demoIndex);
        sb.append("\"start\":{");
        kv(sb, "x", autoStartPose.getX());
        kv(sb, "y", autoStartPose.getY());
        kvLast(sb, "deg", Math.toDegrees(autoStartPose.getHeading()));
        sb.append("},\"segs\":[");
        for (int i = 0; i < segments.size(); i++) {
            PathSegment seg = segments.get(i);
            if (i > 0) sb.append(',');
            sb.append('{');
            kvStr(sb, "type", seg.type.name());
            kvStr(sb, "label", seg.label);
            kv(sb, "x", seg.targetPose.getX());
            kv(sb, "y", seg.targetPose.getY());
            kv(sb, "deg", Math.toDegrees(seg.targetPose.getHeading()));
            if (seg.isCurve()) {
                BezierCurve c = seg.curve;
                kv(sb, "length", c.getLengthMeters());
                appendArray(sb, "sx", c.getSampleXMeters());
                appendArray(sb, "sy", c.getSampleYMeters());
                appendArray(sb, "sv", c.getSampleMaxSpeedMps());
                sb.append("\"cp\":[");
                double[][] cp = c.getControlPointsMeters();
                for (int j = 0; j < cp.length; j++) {
                    if (j > 0) sb.append(',');
                    sb.append('[').append(num(cp[j][0])).append(',').append(num(cp[j][1])).append(']');
                }
                sb.append("],");
            }
            kvLast(sb, "max", seg.maxSpeedMps);
            sb.append('}');
        }
        sb.append("]}");
        return sb.toString();
    }

    private static void appendArray(StringBuilder sb, String k, double[] values) {
        sb.append('"').append(k).append("\":[");
        for (int i = 0; i < values.length; i++) {
            if (i > 0) sb.append(',');
            sb.append(num(values[i]));
        }
        sb.append("],");
    }

    private static String num(double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? "null" : String.format(Locale.US, "%.5f", v);
    }

    private static void kv(StringBuilder sb, String k, double v) {
        sb.append('"').append(k).append("\":").append(num(v)).append(',');
    }

    private static void kv(StringBuilder sb, String k, boolean v) {
        sb.append('"').append(k).append("\":").append(v).append(',');
    }

    private static void kvStr(StringBuilder sb, String k, String v) {
        sb.append('"').append(k).append("\":\"").append(jsonEscape(v)).append("\",");
    }

    private static void kvLast(StringBuilder sb, String k, double v) {
        kv(sb, k, v);
        sb.setLength(sb.length() - 1);
    }

    private static void kvLast(StringBuilder sb, String k, boolean v) {
        kv(sb, k, v);
        sb.setLength(sb.length() - 1);
    }

    private static String jsonEscape(String s) {
        if (s == null) return "";
        StringBuilder out = new StringBuilder(s.length() + 8);
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            if (c == '"' || c == '\\') {
                out.append('\\').append(c);
            } else if (c < 0x20) {
                out.append(' ');
            } else {
                out.append(c);
            }
        }
        return out.toString();
    }

    // =====================================================================
    // 14. 工具方法
    // =====================================================================

    /** 對應 SwerveModule.angleWrap（真實 MathUtils），包到 -π ~ π */
    static double angleWrap(double rad) {
        return MathUtils.normalizeRadians(rad, false);
    }

    /** 包到 0 ~ 2π */
    static double angleWrapPositive(double rad) {
        return MathUtils.normalizeRadians(rad, true);
    }

    private static double clamp(double v, double min, double max) {
        return MathUtils.clamp(v, min, max);
    }

    private static SwerveModuleState copy(SwerveModuleState s) {
        return new SwerveModuleState(s.speedMetersPerSecond, s.angle);
    }

    private static double parse(String s) {
        try {
            double v = Double.parseDouble(s.trim());
            return Double.isNaN(v) ? 0 : clamp(v, -1, 1);
        } catch (NumberFormatException e) {
            return 0;
        }
    }

    private static Map<String, String> parseQuery(String q) {
        Map<String, String> map = new HashMap<>();
        if (q == null) return map;
        for (String part : q.split("&")) {
            int eq = part.indexOf('=');
            if (eq > 0) map.put(part.substring(0, eq), part.substring(eq + 1));
        }
        return map;
    }

    private static String readBody(HttpExchange ex) throws IOException {
        try (InputStream in = ex.getRequestBody()) {
            return new String(in.readAllBytes(), StandardCharsets.UTF_8);
        }
    }

    private static void send(HttpExchange ex, int code, String type, byte[] body) throws IOException {
        ex.getResponseHeaders().set("Content-Type", type);
        ex.getResponseHeaders().set("Cache-Control", "no-store");
        ex.sendResponseHeaders(code, body.length);
        try (OutputStream out = ex.getResponseBody()) {
            out.write(body);
        }
    }

    // =====================================================================
    // 15. 內部類別：Fault（單顆模組的故障）
    // =====================================================================

    static class Fault {
        boolean driveReversed;     // 驅動馬達方向反（driveMotorReversed 設錯 / 馬達線接反）
        boolean servoReversed;     // 轉向伺服方向反（turnServoReversed 設錯）
        boolean encoderReversed;   // 編碼器方向反（absoluteEncoderReversed 設錯）
        double offsetErrDeg;       // 零點 offset 偏差 (deg)
        double voltsErrPct;        // 編碼器實際最高電壓跟設定差幾 %（analogMaxVolts 量錯）
        double stiction;           // 伺服額外靜摩擦：疊加在全車伺服死區上 (power，0 ~ 1)
        double servoScale = 1.0;   // 伺服速度倍率（1 = 正常）
        double driveScale = 1.0;   // 驅動力倍率（1 = 正常，< 1 = 馬達弱 / 打滑）
        double noiseDeg;           // 編碼器雜訊（標準差，deg）
        boolean encoderDead;       // 編碼器斷線（讀值固定 0 V）

        void clear() {
            driveReversed = servoReversed = encoderReversed = encoderDead = false;
            offsetErrDeg = voltsErrPct = stiction = noiseDeg = 0;
            servoScale = driveScale = 1.0;
        }
    }

    // =====================================================================
    // 16. 內部類別：SimModule（照抄 SwerveModule 的控制邏輯 + 假硬體）
    // =====================================================================

    static class SimModule {
        // 16-1 驅動前饋（對應 SwerveModule.kDriveFeedforward，真實類別）
        private static final SimpleMotorFeedforward kDriveFeedforward =
                new SimpleMotorFeedforward(DriveConstants.kDriveKsPower, DriveConstants.kDriveKvPowerPerMps);

        final String name;
        final PidfGains turnPidf;
        final PIDController turningPidController;
        final Fault fault;

        // 16-2 假硬體狀態
        double trueAngleRad = 0.0;      // 輪子「真正」朝向 (rad)
        double measuredRad = 0.0;       // 程式讀到的角度（getTurningPosition）
        double wheelSpeedMps = 0.0;     // 輪子實際線速度 (m/s)
        double servoOmegaRadPerSec = 0.0;    // 伺服實際角速度 (rad/s，含方向反 / 靜摩擦 / 倍率)
        double cmdServoOmegaRadPerSec = 0.0; // 程式以為的伺服角速度 = 轉向功率 × 最高轉速 (rad/s)
        double targetMps = 0.0;         // 驅動目標輪速 (m/s，optimize 後、× 平均 cos 前；停止 = 0)

        // 16-3 對應 SwerveModule 的硬體快取
        double lastDrivePower = 0.0;
        double lastTurnPower = 0.0;

        // 16-4 顯示用
        boolean active = false;
        double optAngleRad = 0.0;
        double optPower = 0.0;
        double cosFactor = 1.0;
        double preClampPower = 0.0;     // × 平均 cos 之後、clamp 之前的驅動功率（檢查 ≤ 1 用）

        // * 假的零點電壓位置：輪子朝前時編碼器的原始角度，每顆不同（像實車一樣不會剛好在 0°）
        private static final double[] kBaseOffsetsDeg = {37, 143, 251, 312};
        private static int nextIndex = 0;
        final double baseOffsetRad;

        SimModule(PodConfig config, Fault fault) {
            this.baseOffsetRad = Math.toRadians(kBaseOffsetsDeg[(nextIndex++) % 4]);
            this.name = config.podName;
            this.turnPidf = config.turnPidf;
            this.fault = fault;
            turningPidController = new PIDController(turnPidf.kP, turnPidf.kI, turnPidf.kD);
        }

        /**
         * 假編碼器：真正角度 → 電壓 → 程式算出的角度（對應 getAbsoluteEncoderRad）
         *   假設 offset 已正確校正（零點 = 真正 0°），故障會讓讀值偏掉
         */
        double readEncoder(Random random) {
            // 16-5 真正角度 → 編碼器原始角度 0 ~ 2π
            //      encoderReversed = 編碼器實際方向反了，但程式的 absoluteEncoderReversed 沒跟著改
            //      → 程式讀到的角度變成「−真正角度」
            double dir = fault.encoderReversed ? -1.0 : 1.0;
            double raw = angleWrapPositive(dir * trueAngleRad + baseOffsetRad);

            // 16-6 電壓換算：實際最高電壓跟 analogMaxVolts 差 voltsErrPct %
            //      fraction = 電壓 / 設定範圍，超出就被夾住（對應 getRawAngleRad 的 clamp）
            double fraction = raw / (2 * Math.PI) * (1.0 + fault.voltsErrPct / 100.0);
            if (fault.encoderDead) fraction = 0.0;
            fraction = clamp(fraction, 0.0, 1.0);

            // 16-7 扣掉 offset（對應 getAbsoluteEncoderRad），offset 偏差 = 存的 offset 跟真正零點差多少
            double angle = fraction * 2 * Math.PI - baseOffsetRad - Math.toRadians(fault.offsetErrDeg);

            // 16-8 雜訊
            if (fault.noiseDeg > 0) angle += Math.toRadians(fault.noiseDeg) * random.nextGaussian();
            return angleWrap(angle);
        }

        /** 假硬體動一步：伺服轉動、輪子轉速 */
        void stepHardware(double dt, double servoMaxRadPerSec, double servoDeadbandPower, double batteryVolts) {
            // 16-9 伺服：方向反 / 死區 + 額外靜摩擦 / 速度倍率
            double p = fault.servoReversed ? -lastTurnPower : lastTurnPower;
            double deadband = Math.min(servoDeadbandPower + fault.stiction, 0.95);
            servoOmegaRadPerSec = servoOmegaFromPower(p, deadband) * servoMaxRadPerSec * fault.servoScale;
            trueAngleRad = angleWrap(trueAngleRad + servoOmegaRadPerSec * dt);

            // 16-10 驅動：方向反 / 力量倍率（忽略慣性）
            // * 功率 × 電池電壓 → 等效 12 V 功率，扣掉靜摩擦 kS 後除以 kV（假設前饋常數量得準）
            // * kS = 0、kV = 1 / kPhysicalMax、12 V 時 = 功率 × kPhysicalMax，跟舊版模型相同
            double d = fault.driveReversed ? -lastDrivePower : lastDrivePower;
            double power12 = d * batteryVolts / DriveConstants.kNominalVoltageVolts;
            double magnitudeMps = Math.max(0.0, Math.abs(power12) - DriveConstants.kDriveKsPower)
                    / DriveConstants.kDriveKvPowerPerMps;
            wheelSpeedMps = Math.signum(power12) * magnitudeMps * fault.driveScale;
        }

        /** 對應 SwerveModule.setDesiredState(state, batteryVolts, driveScale) */
        void setDesiredState(SwerveModuleState state, double batteryVolts, double driveScale) {
            // 16-11 速度太小就停止
            if (Math.abs(state.speedMetersPerSecond) < ModuleConstants.kMinDriveSpeedMps) {
                active = false;
                cosFactor = 0;
                preClampPower = 0;
                stop();
                return;
            }
            active = true;

            // 16-12 速度 (m/s) → 12 V 下的功率（前饋）→ 電壓補償
            // ! 電壓讀不到（≤ 0 或 NaN）時當成標稱電壓，避免除以 0
            double volts = (batteryVolts > 0.0 && !Double.isInfinite(batteryVolts) && !Double.isNaN(batteryVolts))
                    ? batteryVolts : DriveConstants.kNominalVoltageVolts;
            double power12 = kDriveFeedforward.calculate(state.speedMetersPerSecond);
            double power = power12 * (DriveConstants.kNominalVoltageVolts / volts);

            // 16-12-1 乘上四輪共用的降速倍率（夾在 0 ~ 1，NaN 當成 1）
            cosFactor = Double.isNaN(driveScale) ? 1.0 : clamp(driveScale, 0.0, 1.0);
            applyState(power * cosFactor, state.angle.getRadians());
            // * optimize 只會翻正負號：功率被翻了，目標輪速也跟著翻
            targetMps = (Math.signum(optPower) == Math.signum(power))
                    ? state.speedMetersPerSecond : -state.speedMetersPerSecond;
        }

        /** 對應 SwerveModule.applyState（ignoreAngle = false；平均 cos 已乘進 power） */
        void applyState(double power, double angleRad) {
            double current = measuredRad;
            SwerveModuleState state = SwerveModuleState.optimize(
                    new SwerveModuleState(power, new Rotation2d(angleRad)), new Rotation2d(current));
            optAngleRad = state.angle.getRadians();
            optPower = state.speedMetersPerSecond;

            double drivePower = state.speedMetersPerSecond;
            preClampPower = drivePower;
            setDrivePower(clamp(drivePower, -1.0, 1.0));

            setTurnPower(calculateTurn(current, state.angle.getRadians()));
        }

        /** 對應 SwerveModule.calculateTurn */
        double calculateTurn(double currentRad, double targetRad) {
            double errorRad = angleWrap(targetRad - currentRad);
            if (Math.abs(errorRad) < ModuleConstants.kTurningDeadbandRad) {
                turningPidController.reset();
                return 0.0;
            }
            double output = turningPidController.calculate(-errorRad, 0.0)
                    + turnPidf.kF * Math.signum(errorRad);
            return clamp(output, -1.0, 1.0);
        }

        /** 對應 SwerveModule.stop */
        void stop() {
            targetMps = 0.0;
            setDrivePower(0);
            setTurnPower(0);
            turningPidController.reset();
        }

        // 對應 SwerveModule 的硬體快取寫入
        void setDrivePower(double power) {
            if (shouldWrite(power, lastDrivePower, ModuleConstants.kDriveCachingTolerance)) {
                lastDrivePower = power;
            }
        }

        void setTurnPower(double power) {
            if (shouldWrite(power, lastTurnPower, ModuleConstants.kTurnCachingTolerance)) {
                lastTurnPower = power;
            }
        }

        static boolean shouldWrite(double power, double lastPower, double tolerance) {
            return Math.abs(power - lastPower) > tolerance || (power == 0 && lastPower != 0);
        }
    }
}
