package desktopsim;

import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;

import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.ModuleConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.OIConstants;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.controller.PIDController;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.gamepad.SlewRateLimiter;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveDriveKinematics;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.SwerveModuleState;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.util.MathUtils;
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
import java.util.HashMap;
import java.util.Locale;
import java.util.Map;
import java.util.Random;

/**
 * 電腦版 Swerve 模擬器（不接機器人，用電腦上的搖桿測試計算）
 *
 *   直接使用 TeamCode 裡的真實類別：
 *     Constants（尺寸、速度上限、PIDF、死區、加速度限制）
 *     SolversLib：SlewRateLimiter / ChassisSpeeds / SwerveDriveKinematics /
 *                 SwerveModuleState.optimize / PIDController
 *   無法直接使用的（需要硬體）就照抄邏輯，並註明對應原始檔：
 *     SwerveJoystickCmd.execute()、SwerveSubsystem.drive() / setModuleStates()、
 *     SwerveModule.setDesiredState() / applyState() / calculateTurn()
 *   ! 修改上面這些方法時，這裡要一起改，否則模擬結果跟實車不同
 *
 *   可以注入硬體故障（馬達反轉、伺服反轉、offset 偏差、陀螺儀反向…），
 *   看程式在「硬體裝錯 / 設定錯」時會出現什麼症狀。
 *
 *   搖桿由瀏覽器的 Gamepad API 讀取，透過 HTTP 傳給這支程式。
 *   打開 http://localhost:8765 即可。
 *
 * 檔案分區：
 *   1. 欄位：模擬設定
 *   2. 欄位：故障設定（全車）
 *   3. 欄位：模擬狀態
 *   4. 主程式 / HTTP
 *   5. 主迴圈（對應 Swerve_TeleOp.runOpMode 的 while 迴圈）
 *   6. 搖桿駕駛（對應 SwerveJoystickCmd.execute）
 *   7. 底盤輸出（對應 SwerveSubsystem.drive / setModuleStates）
 *   8. 物理模擬（假的機器人）
 *   9. 自動檢查
 *  10. JSON 輸出
 *  11. 工具方法
 *  12. 內部類別：Fault（單顆模組的故障）
 *  13. 內部類別：SimModule（對應 SwerveModule + 假硬體）
 */
public class SwerveDesktopSim {

    // =====================================================================
    // 1. 欄位：模擬設定
    // =====================================================================

    private static final int kPort = 8765;

    // * 假伺服：power 1.0 時每秒轉幾 rad（Axon CR 模式約 6 ~ 10 rad/s）
    // ? 實際轉速未量測，只影響轉向追角度的快慢，不影響計算是否正確
    private double servoMaxRadPerSec = 8.0;

    // =====================================================================
    // 2. 欄位：故障設定（全車），單顆模組的故障在 Fault 類別
    // =====================================================================

    private boolean gyroReversed = false;       // 陀螺儀方向反（例如 Hub 方向設錯）
    private double gyroDriftDegPerSec = 0.0;    // 陀螺儀漂移（deg/s）
    private boolean gyroMissing = false;        // 找不到陀螺儀（GyroType.NONE，朝向固定 0）
    private int swapMode = 0;                   // 硬體名稱對調：0 無、1 FL↔FR、2 FL↔BL、3 FL↔BR、4 FR↔BR
    private long loopPeriodMs = 15;             // OpMode 一圈的時間（太慢時 PID 容易振盪）

    private final Fault[] faults = {new Fault(), new Fault(), new Fault(), new Fault()};

    // =====================================================================
    // 3. 欄位：模擬狀態
    // =====================================================================

    // 3-1 搖桿輸入（瀏覽器傳來，FTC 慣例：往前推 = 負、往右推 = 正）
    private double inLx, inLy, inRx;
    private boolean inA, inLb;
    private boolean prevA, prevLb;
    private long lastInputMs = 0;

    // 3-2 駕駛狀態
    private boolean fieldRelative = true;               // 對應 Swerve_TeleOp.fieldRelative
    private SlewRateLimiter xLimiter, yLimiter, turningLimiter;

    // 3-3 假機器人（場地座標：+x 往前遠離聯盟牆，+y 往左，逆時針為正）
    private double poseX, poseY, trueHeadingRad;
    private double gyroRawRad = 0.0;                    // 陀螺儀自己累積的角度（含反向 / 漂移）
    private double gyroZeroRad = 0.0;                   // 按 A 時的陀螺儀讀值
    private double trueHeadingAtZeroRad = 0.0;          // 按 A 時的真實朝向（= 駕駛心中的場地前方）

    // 3-4 四顆模組（陣列順序 = 程式裡的 FL, FR, BL, BR）
    private final SimModule[] modules = new SimModule[4];
    private int[] physicalIndex = {0, 1, 2, 3};         // 程式的第 i 顆模組，實際裝在哪個位置

    // 3-5 中間計算結果（給畫面顯示）
    private double dbX, dbY, dbT;                       // 死區後
    private double slX, slY, slT;                       // SlewRateLimiter 後（-1 ~ 1）
    private double cmdVx, cmdVy, cmdOmega;              // 送進 drive() 的速度
    private ChassisSpeeds robotSpeeds = new ChassisSpeeds();
    private final SwerveModuleState[] rawStates = new SwerveModuleState[4];   // 運動學結果
    private final SwerveModuleState[] normStates = new SwerveModuleState[4];  // normalize 後
    private double normalizeScale = 1.0;
    private ChassisSpeeds actualRobotSpeeds = new ChassisSpeeds();
    private double actualFieldVx, actualFieldVy;
    private final double[] slipMps = new double[4];     // 各實體位置的輪子打滑速度
    private double loopDtMs;

    private final Random random = new Random();
    private volatile String latestJson = "{}";

    // =====================================================================
    // 4. 主程式 / HTTP
    // =====================================================================

    public static void main(String[] args) throws Exception {
        Path webDir = Paths.get(args.length > 0 ? args[0] : "web").toAbsolutePath();
        SwerveDesktopSim sim = new SwerveDesktopSim();
        sim.reset();

        HttpServer server = HttpServer.create(new InetSocketAddress("127.0.0.1", kPort), 0);

        // 4-1 網頁
        server.createContext("/", ex -> {
            byte[] html = Files.readAllBytes(webDir.resolve("index.html"));
            send(ex, 200, "text/html; charset=utf-8", html);
        });

        // 4-2 瀏覽器送搖桿：body = "lx,ly,rx,a,lb"，回傳最新狀態 JSON
        server.createContext("/input", ex -> {
            String body = readBody(ex);
            sim.setInput(body);
            send(ex, 200, "application/json", sim.latestJson.getBytes(StandardCharsets.UTF_8));
        });

        // 4-3 重設位置（故障設定保留）
        server.createContext("/reset", ex -> {
            synchronized (sim) { sim.reset(); }
            send(ex, 200, "text/plain", "ok".getBytes(StandardCharsets.UTF_8));
        });

        // 4-4 設定：/set?m=0&k=driveReversed&v=1（m = -1 代表全車設定）
        server.createContext("/set", ex -> {
            Map<String, String> q = parseQuery(ex.getRequestURI().getRawQuery());
            synchronized (sim) { sim.applySetting(q.get("m"), q.get("k"), q.get("v")); }
            send(ex, 200, "text/plain", "ok".getBytes(StandardCharsets.UTF_8));
        });

        // 4-5 清除所有故障
        server.createContext("/clear", ex -> {
            synchronized (sim) { sim.clearFaults(); }
            send(ex, 200, "text/plain", "ok".getBytes(StandardCharsets.UTF_8));
        });

        server.start();
        System.out.println("Swerve simulator: http://localhost:" + kPort);

        // 4-6 主迴圈
        long last = System.nanoTime();
        while (true) {
            long now = System.nanoTime();
            double dt = (now - last) / 1e9;
            last = now;
            long period;
            synchronized (sim) {
                sim.loop(dt);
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
        lastInputMs = System.currentTimeMillis();
    }

    private void reset() {
        poseX = 0; poseY = 0; trueHeadingRad = 0;
        gyroRawRad = 0; gyroZeroRad = 0; trueHeadingAtZeroRad = 0;
        PodConfig[] pods = DriveConstants.kAllPods;
        for (int i = 0; i < 4; i++) modules[i] = new SimModule(pods[i], faults[i]);
        createLimiters();
    }

    private void clearFaults() {
        for (int i = 0; i < 4; i++) faults[i].clear();
        gyroReversed = false;
        gyroDriftDegPerSec = 0;
        gyroMissing = false;
        swapMode = 0;
        updateSwap();
        loopPeriodMs = 15;
        servoMaxRadPerSec = 8.0;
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
        boolean on = val != 0;

        // 4-7 全車設定
        if (idx < 0) {
            switch (k) {
                case "gyroReversed": gyroReversed = on; break;
                case "gyroDrift": gyroDriftDegPerSec = val; break;
                case "gyroMissing": gyroMissing = on; break;
                case "swap": swapMode = (int) val; updateSwap(); break;
                case "loopMs": loopPeriodMs = (long) MathUtils.clamp(val, 5, 200); break;
                case "servoSpeed": servoMaxRadPerSec = MathUtils.clamp(val, 0.5, 30); break;
                default: break;
            }
            return;
        }

        // 4-8 單顆模組故障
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
    // 5. 主迴圈（對應 Swerve_TeleOp.runOpMode 的 while 迴圈）
    // =====================================================================

    private void loop(double dt) {
        loopDtMs = dt * 1000;

        // 5-1 搖桿超過 0.5 秒沒更新（網頁關掉 / 搖桿斷線）→ 當作放開
        if (System.currentTimeMillis() - lastInputMs > 500) {
            inLx = inLy = inRx = 0; inA = inLb = false;
        }

        // 5-2 先讓假機器人依「目前實際輪子狀態」移動一步（相當於真實世界）
        stepPhysics(dt);

        // 5-3 handleButtons()：A 重設陀螺儀、LB 切換模式（按下瞬間觸發）
        if (inA && !prevA) {
            gyroZeroRad = gyroRawRad;
            trueHeadingAtZeroRad = trueHeadingRad;
        }
        if (inLb && !prevLb) fieldRelative = !fieldRelative;
        prevA = inA; prevLb = inLb;

        // 5-4 joystickCmd.execute()，搖桿符號跟 Swerve_TeleOp 一樣全部加負號
        execute(-inLy, -inLx, -inRx, fieldRelative);
    }

    /** 對應 SwerveSubsystem.readGyroHeading()：陀螺儀讀到的朝向 (rad, -π ~ π) */
    private double getGyroHeadingRad() {
        if (gyroMissing) return 0.0;
        return angleWrap(gyroRawRad - gyroZeroRad);
    }

    // =====================================================================
    // 6. 搖桿駕駛（照抄 SwerveJoystickCmd.execute）
    // =====================================================================

    private void execute(double xIn, double yIn, double turnIn, boolean fieldOriented) {
        // 6-1 死區
        dbX = applyDeadband(xIn);
        dbY = applyDeadband(yIn);
        dbT = applyDeadband(turnIn);

        // 6-2 SlewRateLimiter（真實類別），再乘上速度上限
        slX = xLimiter.calculate(dbX);
        slY = yLimiter.calculate(dbY);
        slT = turningLimiter.calculate(dbT);
        cmdVx = slX * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond;
        cmdVy = slY * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond;
        cmdOmega = slT * DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond;

        // 6-3 輸出到底盤
        drive(cmdVx, cmdVy, cmdOmega, fieldOriented);
    }

    private static double applyDeadband(double value) {
        return Math.abs(value) > OIConstants.kDeadband ? value : 0.0;
    }

    private void createLimiters() {
        xLimiter = new SlewRateLimiter(DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond);
        yLimiter = new SlewRateLimiter(DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond);
        turningLimiter = new SlewRateLimiter(DriveConstants.kTeleDriveMaxAngularAccelerationUnitsPerSecond);
    }

    // =====================================================================
    // 7. 底盤輸出（照抄 SwerveSubsystem.drive / setModuleStates）
    // =====================================================================

    private void drive(double vx, double vy, double omega, boolean fieldRel) {
        // 7-1 field-centric 轉機器人座標（真實 ChassisSpeeds）
        robotSpeeds = fieldRel
                ? ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, new Rotation2d(getGyroHeadingRad()))
                : new ChassisSpeeds(vx, vy, omega);

        // 7-2 逆運動學（真實 kDriveKinematics）
        SwerveModuleState[] states = DriveConstants.kDriveKinematics.toSwerveModuleStates(robotSpeeds);
        double maxBefore = 0;
        for (int i = 0; i < 4; i++) {
            rawStates[i] = copy(states[i]);
            maxBefore = Math.max(maxBefore, Math.abs(states[i].speedMetersPerSecond));
        }

        // 7-3 normalize（真實 SwerveDriveKinematics.normalizeWheelSpeeds）
        SwerveDriveKinematics.normalizeWheelSpeeds(states, DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        double maxAfter = 0;
        for (int i = 0; i < 4; i++) {
            normStates[i] = copy(states[i]);
            maxAfter = Math.max(maxAfter, Math.abs(states[i].speedMetersPerSecond));
        }
        normalizeScale = maxBefore > 1e-9 ? maxAfter / maxBefore : 1.0;

        // 7-4 每顆模組 setDesiredState（讀角度用「假編碼器」，含故障）
        for (int i = 0; i < 4; i++) {
            modules[i].measuredRad = modules[i].readEncoder(random);
            modules[i].setDesiredState(states[i]);
        }
    }

    // =====================================================================
    // 8. 物理模擬（假的機器人）
    // =====================================================================

    private void stepPhysics(double dt) {
        // 8-1 每顆模組的硬體動作（含故障），放到它「實際安裝的位置」
        SwerveModuleState[] actual = new SwerveModuleState[4];
        for (int i = 0; i < 4; i++) {
            SimModule m = modules[i];
            m.stepHardware(dt, servoMaxRadPerSec);
            actual[physicalIndex[i]] = new SwerveModuleState(
                    m.wheelSpeedMps, new Rotation2d(m.trueAngleRad));
        }

        // 8-2 正運動學（最小平方）算出機器人實際速度
        // * 四輪方向互相矛盾時，算出來的是「平均」結果，矛盾的部分就是打滑
        actualRobotSpeeds = DriveConstants.kDriveKinematics.toChassisSpeeds(actual);

        // 8-3 打滑量：實際輪速向量 − 剛體運動應有的輪速向量
        SwerveModuleState[] rigid = DriveConstants.kDriveKinematics.toSwerveModuleStates(actualRobotSpeeds);
        for (int p = 0; p < 4; p++) {
            double ax = actual[p].speedMetersPerSecond * actual[p].angle.getCos();
            double ay = actual[p].speedMetersPerSecond * actual[p].angle.getSin();
            double rx = rigid[p].speedMetersPerSecond * rigid[p].angle.getCos();
            double ry = rigid[p].speedMetersPerSecond * rigid[p].angle.getSin();
            slipMps[p] = Math.hypot(ax - rx, ay - ry);
        }

        // 8-4 積分位置與朝向
        double omega = actualRobotSpeeds.omegaRadiansPerSecond;
        double mid = trueHeadingRad + omega * dt / 2;
        actualFieldVx = actualRobotSpeeds.vxMetersPerSecond * Math.cos(mid)
                - actualRobotSpeeds.vyMetersPerSecond * Math.sin(mid);
        actualFieldVy = actualRobotSpeeds.vxMetersPerSecond * Math.sin(mid)
                + actualRobotSpeeds.vyMetersPerSecond * Math.cos(mid);
        poseX += actualFieldVx * dt;
        poseY += actualFieldVy * dt;
        trueHeadingRad = angleWrap(trueHeadingRad + omega * dt);

        // 8-5 陀螺儀（可能反向 / 漂移）
        gyroRawRad = angleWrap(gyroRawRad + (gyroReversed ? -omega : omega) * dt
                + Math.toRadians(gyroDriftDegPerSec) * dt);
    }

    // =====================================================================
    // 9. 自動檢查
    // =====================================================================

    /** 9-1 正運動學驗算：目標輪子狀態推回去，要等於 normalize 縮放後的指令速度 */
    private double fkErrorMps() {
        ChassisSpeeds back = DriveConstants.kDriveKinematics.toChassisSpeeds(normStates);
        double ex = back.vxMetersPerSecond - robotSpeeds.vxMetersPerSecond * normalizeScale;
        double ey = back.vyMetersPerSecond - robotSpeeds.vyMetersPerSecond * normalizeScale;
        double ew = (back.omegaRadiansPerSecond - robotSpeeds.omegaRadiansPerSecond * normalizeScale)
                * DriveConstants.kDriveBaseRadiusMeters;
        return Math.sqrt(ex * ex + ey * ey + ew * ew);
    }

    /** 9-2 輪子沒超過物理上限 */
    private boolean speedsWithinLimit() {
        for (SwerveModuleState s : normStates) {
            if (s != null && Math.abs(s.speedMetersPerSecond) > DriveConstants.kPhysicalMaxSpeedMetersPerSecond + 1e-6) {
                return false;
            }
        }
        return true;
    }

    /** 9-3 optimize 後的目標角跟目前讀值差 ≤ 90° */
    private boolean optimizeWithin90() {
        for (SimModule m : modules) {
            if (m.active && Math.abs(angleWrap(m.optAngleRad - m.measuredRad)) > Math.toRadians(90.5)) {
                return false;
            }
        }
        return true;
    }

    /** 9-4 實際移動方向 vs 駕駛想要的方向（場地座標，deg）；沒在平移時回傳 NaN */
    private double directionErrorDeg() {
        double cmdSpeed = Math.hypot(cmdVx, cmdVy);
        double actSpeed = Math.hypot(actualFieldVx, actualFieldVy);
        if (cmdSpeed < 0.05 || actSpeed < 0.02) return Double.NaN;
        return Math.toDegrees(angleWrap(Math.atan2(actualFieldVy, actualFieldVx) - intendedDirRad()));
    }

    /** 駕駛想要的場地方向：field-centric = 按 A 時車頭方向為前；robot-centric = 目前車頭為前 */
    private double intendedDirRad() {
        double base = fieldRelative ? trueHeadingAtZeroRad : trueHeadingRad;
        return Math.atan2(cmdVy, cmdVx) + base;
    }

    /** 9-5 實際旋轉方向是否跟指令同向（沒在轉時回傳 0） */
    private int rotationCheck() {
        if (Math.abs(cmdOmega) < 0.3) return 0;
        double a = actualRobotSpeeds.omegaRadiansPerSecond;
        if (Math.abs(a) < 0.1) return 2;                  // 幾乎沒轉
        return Math.signum(a) == Math.signum(cmdOmega) ? 1 : -1;
    }

    // =====================================================================
    // 10. JSON 輸出
    // =====================================================================

    private String buildJson() {
        StringBuilder sb = new StringBuilder(6000);
        sb.append('{');
        kv(sb, "connected", System.currentTimeMillis() - lastInputMs < 500);
        kv(sb, "loopMs", loopDtMs);
        kv(sb, "fieldRelative", fieldRelative);
        sb.append("\"input\":{");
        kv(sb, "lx", inLx); kv(sb, "ly", inLy); kv(sb, "rx", inRx);
        kv(sb, "a", inA); kvLast(sb, "lb", inLb);
        sb.append("},\"stage\":{");
        kv(sb, "x", -inLy); kv(sb, "y", -inLx); kv(sb, "t", -inRx);
        kv(sb, "dbX", dbX); kv(sb, "dbY", dbY); kv(sb, "dbT", dbT);
        kv(sb, "slX", slX); kv(sb, "slY", slY); kv(sb, "slT", slT);
        kv(sb, "vx", cmdVx); kv(sb, "vy", cmdVy); kv(sb, "omega", cmdOmega);
        kv(sb, "rvx", robotSpeeds.vxMetersPerSecond);
        kv(sb, "rvy", robotSpeeds.vyMetersPerSecond);
        kv(sb, "romega", robotSpeeds.omegaRadiansPerSecond);
        kvLast(sb, "normScale", normalizeScale);
        sb.append("},\"robot\":{");
        kv(sb, "x", poseX); kv(sb, "y", poseY);
        kv(sb, "headingDeg", Math.toDegrees(trueHeadingRad));
        kv(sb, "gyroDeg", Math.toDegrees(getGyroHeadingRad()));
        kv(sb, "intendedDeg", Math.toDegrees(intendedDirRad()));
        kv(sb, "avx", actualRobotSpeeds.vxMetersPerSecond);
        kv(sb, "avy", actualRobotSpeeds.vyMetersPerSecond);
        kv(sb, "aomega", actualRobotSpeeds.omegaRadiansPerSecond);
        kv(sb, "fvx", actualFieldVx);
        kvLast(sb, "fvy", actualFieldVy);
        sb.append("},\"consts\":{");
        kv(sb, "maxSpeed", DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        kv(sb, "teleSpeed", DriveConstants.kTeleDriveMaxSpeedMetersPerSecond);
        kv(sb, "teleOmega", DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond);
        kv(sb, "track", DriveConstants.kTrackWidthMeters);
        kv(sb, "base", DriveConstants.kWheelBaseMeters);
        kvLast(sb, "deadband", OIConstants.kDeadband);
        sb.append("},\"global\":{");
        kv(sb, "gyroReversed", gyroReversed);
        kv(sb, "gyroDrift", gyroDriftDegPerSec);
        kv(sb, "gyroMissing", gyroMissing);
        kv(sb, "swap", swapMode);
        kv(sb, "loopMs", loopPeriodMs);
        kvLast(sb, "servoSpeed", servoMaxRadPerSec);
        sb.append("},\"checks\":{");
        kv(sb, "fkErr", fkErrorMps());
        kv(sb, "speedOk", speedsWithinLimit());
        kv(sb, "optOk", optimizeWithin90());
        kv(sb, "rot", rotationCheck());
        kvLast(sb, "dirErrDeg", directionErrorDeg());
        sb.append("},\"modules\":[");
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

    private static void kv(StringBuilder sb, String k, double v) {
        sb.append('"').append(k).append("\":")
                .append(Double.isNaN(v) || Double.isInfinite(v) ? "null" : String.format(Locale.US, "%.5f", v))
                .append(',');
    }

    private static void kv(StringBuilder sb, String k, boolean v) {
        sb.append('"').append(k).append("\":").append(v).append(',');
    }

    private static void kvLast(StringBuilder sb, String k, double v) {
        kv(sb, k, v);
        sb.setLength(sb.length() - 1);
    }

    private static void kvLast(StringBuilder sb, String k, boolean v) {
        kv(sb, k, v);
        sb.setLength(sb.length() - 1);
    }

    // =====================================================================
    // 11. 工具方法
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
    // 12. 內部類別：Fault（單顆模組的故障）
    // =====================================================================

    static class Fault {
        boolean driveReversed;     // 驅動馬達方向反（driveMotorReversed 設錯 / 馬達線接反）
        boolean servoReversed;     // 轉向伺服方向反（turnServoReversed 設錯）
        boolean encoderReversed;   // 編碼器方向反（absoluteEncoderReversed 設錯）
        double offsetErrDeg;       // 零點 offset 偏差 (deg)
        double voltsErrPct;        // 編碼器實際最高電壓跟設定差幾 %（analogMaxVolts 量錯）
        double stiction;           // 伺服靜摩擦：|power| 小於此值不會動 (0 ~ 1)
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
    // 13. 內部類別：SimModule（照抄 SwerveModule 的控制邏輯 + 假硬體）
    // =====================================================================

    static class SimModule {
        final String name;
        final PidfGains turnPidf;
        final PIDController turningPidController;
        final Fault fault;

        // 13-1 假硬體狀態
        double trueAngleRad = 0.0;      // 輪子「真正」朝向 (rad)
        double measuredRad = 0.0;       // 程式讀到的角度（getTurningPosition）
        double wheelSpeedMps = 0.0;     // 輪子實際線速度 (m/s)

        // 13-2 對應 SwerveModule 的硬體快取
        double lastDrivePower = 0.0;
        double lastTurnPower = 0.0;

        // 13-3 顯示用
        boolean active = false;
        double optAngleRad = 0.0;
        double optPower = 0.0;
        double cosFactor = 1.0;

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
            // 13-4 真正角度 → 編碼器原始角度 0 ~ 2π
            //      encoderReversed = 編碼器實際方向反了，但程式的 absoluteEncoderReversed 沒跟著改
            //      → 程式讀到的角度變成「−真正角度」
            double dir = fault.encoderReversed ? -1.0 : 1.0;
            double raw = angleWrapPositive(dir * trueAngleRad + baseOffsetRad);

            // 13-5 電壓換算：實際最高電壓跟 analogMaxVolts 差 voltsErrPct %
            //      fraction = 電壓 / 設定範圍，超出就被夾住（對應 getRawAngleRad 的 clamp）
            double fraction = raw / (2 * Math.PI) * (1.0 + fault.voltsErrPct / 100.0);
            if (fault.encoderDead) fraction = 0.0;
            fraction = clamp(fraction, 0.0, 1.0);

            // 13-6 扣掉 offset（對應 getAbsoluteEncoderRad），offset 偏差 = 存的 offset 跟真正零點差多少
            double angle = fraction * 2 * Math.PI - baseOffsetRad - Math.toRadians(fault.offsetErrDeg);

            // 13-7 雜訊
            if (fault.noiseDeg > 0) angle += Math.toRadians(fault.noiseDeg) * random.nextGaussian();
            return angleWrap(angle);
        }

        /** 假硬體動一步：伺服轉動、輪子轉速 */
        void stepHardware(double dt, double servoMaxRadPerSec) {
            // 13-8 伺服：方向反 / 靜摩擦 / 速度倍率
            double p = fault.servoReversed ? -lastTurnPower : lastTurnPower;
            if (Math.abs(p) < fault.stiction) p = 0;
            trueAngleRad = angleWrap(trueAngleRad + p * servoMaxRadPerSec * fault.servoScale * dt);

            // 13-9 驅動：方向反 / 力量倍率（忽略慣性）
            double d = fault.driveReversed ? -lastDrivePower : lastDrivePower;
            wheelSpeedMps = d * fault.driveScale * DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
        }

        /** 對應 SwerveModule.setDesiredState */
        void setDesiredState(SwerveModuleState state) {
            if (Math.abs(state.speedMetersPerSecond) < 0.001) {
                active = false;
                cosFactor = 0;
                stop();
                return;
            }
            active = true;
            applyState(state.speedMetersPerSecond / DriveConstants.kPhysicalMaxSpeedMetersPerSecond,
                    state.angle.getRadians());
        }

        /** 對應 SwerveModule.applyState（cosScaling = true、ignoreAngle = false） */
        void applyState(double power, double angleRad) {
            double current = measuredRad;
            SwerveModuleState state = SwerveModuleState.optimize(
                    new SwerveModuleState(power, new Rotation2d(angleRad)), new Rotation2d(current));
            optAngleRad = state.angle.getRadians();
            optPower = state.speedMetersPerSecond;

            double drivePower = state.speedMetersPerSecond;
            double angleError = angleWrap(state.angle.getRadians() - current);
            cosFactor = Math.cos(angleError);
            drivePower *= cosFactor;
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
