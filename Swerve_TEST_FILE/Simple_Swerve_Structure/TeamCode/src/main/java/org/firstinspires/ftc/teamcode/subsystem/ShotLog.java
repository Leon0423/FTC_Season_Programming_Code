package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Swerve.Constants.TeleOpStartConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.arch.utils.LiveTune;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.AimConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.Alliance;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.SubsystemConstants.TurretConstants;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * 實測：在最近、最遠的位置各記一筆最好的轉速，中間的距離由 Flywheel.rpmForDistance() 補
 * 一個 ShotLog 管一座飛輪：雙砲台車有兩個，記錄檔與轉速表都分開
 * ! 只在主迴圈呼叫，沒有給別的執行緒用
 */
public final class ShotLog {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private static final String[] kFileNames = {"swerve_shots", "swerve_shots_a", "swerve_shots_b"};   // 照 Flywheel.kSingle、kPairA、kPairB
    private static final String kHeader = "id,time_ms,alliance,half,x_in,y_in,heading_deg,aim_x_in,aim_y_in,rpm,actual_rpm";

    // 1-1 小參數（鎖死，不調）
    public static final int kMinShots = 2;                 // 少於這麼多筆不算
    private static final double kMinSpreadCm = 25.0;       // 最近與最遠至少差這麼多
    private static final double kSameSpotCm = 10.0;        // 距離差這麼多以內的算同一格，轉速取平均
    private static final double kGravityInches = 386.1;    // 重力加速度，單位 in/s²
    private static final double kDoubtRpm = 100.0;         // 跟其他筆猜的差超過這麼多就標出來
    private static final double kMaxTestRpm = 6000.0;
    private static final double kRpmStep = 25.0;           // 單位 RPM，開始實測時
    private static final double kRecordMaxMps = 0.1;       // 車子比這快就不記

    // 1-2 車上的東西
    private final SwerveSubsystem swerve;
    private final AimTarget aim;
    private final Turret turret;
    private final Flywheel flywheel;
    private final int side;                                // Flywheel.kSingle、kPairA、kPairB
    private final TurretConfig config;                     // 距離從這座砲台的轉軸量

    // 1-3 實測流程
    private boolean testing = false;
    private boolean recordAsked = false;                   // true = 網頁按了記下
    private boolean placed = false;                        // true = 有人在網頁上把車子擺到真正的位置
    private double testRpm = FlywheelConstants.kNoTargetRpm;
    private String note = "";                              // 剛剛做了什麼、為什麼不能記
    private Fit fit;                                       // 記錄有變才重算

    // 1-4 記錄
    private final File folder;
    private final List<Shot> shots = new ArrayList<>();
    private final List<Shot> removed = new ArrayList<>();
    private String problem = "";                           // 存檔出錯時的說明

    public ShotLog(SwerveSubsystem swerve, AimTarget aim, Turret turret, Flywheel flywheel) {
        this(AppUtil.FIRST_FOLDER, swerve, aim, turret, flywheel, flywheel.getSide(), turret.getConfig());
    }

    /** 檢查程式用：指定存在哪個資料夾，只能記錄與計算 */
    public ShotLog(File folder) {
        this(folder, null, null, null, null, 0, TurretConstants.kMain);
    }

    /** 檢查程式用：指定哪一座 */
    public ShotLog(File folder, int side, TurretConfig config) {
        this(folder, null, null, null, null, side, config);
    }

    private ShotLog(File folder, SwerveSubsystem swerve, AimTarget aim, Turret turret, Flywheel flywheel,
                    int side, TurretConfig config) {
        this.folder = folder;
        this.side = side;
        this.config = config;
        this.swerve = swerve;
        this.aim = aim;
        this.turret = turret;
        this.flywheel = flywheel;
        load();
        fit = fit();
    }

    // =====================================================================
    // 2. 實測流程：開始、記下、套用、還原
    // =====================================================================

    /** 2-1 開始 / 結束 */
    public void setTesting(boolean on) {
        if (testing == on) return;
        testing = on;
        recordAsked = false;
        if (on && flywheel.getTargetRpm() > 0.0) setTestRpm(Math.rint(flywheel.getTargetRpm() / kRpmStep) * kRpmStep);
    }

    public boolean isTesting() {
        return testing;
    }

    /** 2-2 試射的轉速 (RPM) */
    public double getTestRpm() {
        return testRpm;
    }

    public void setTestRpm(double rpm) {
        testRpm = SwerveMath.clamp(rpm, 0.0, kMaxTestRpm);
    }

    /** 轉速換成算出來的，從這裡開始微調 */
    public void useFit() {
        double rpm = fitHere();
        if (!Double.isNaN(rpm)) setTestRpm(Math.rint(rpm));
    }

    /** 2-3 網頁按「記下來」：下一圈才記 */
    public void askRecord() {
        recordAsked = true;
    }

    /** 每圈讀完感測器之後呼叫一次 */
    public void recordIfAsked() {
        if (recordAsked) record();
        recordAsked = false;
    }

    /** 記下現在這一刻 */
    public void record() {
        double speedMps = swerve.getSpeedMps();
        if (!testing) {
            show("! 沒有記：先開始實測");
        } else if (!isPlaceKnown()) {
            show("! 沒有記：還不知道車子在場地哪裡，先在電腦的場地圖上把車子擺好");
        } else if (!aim.hasSolution()) {
            show("! 沒有記：位置不能相信，Pinpoint 斷線過就按手把 1 的 A");
        } else if (speedMps > kRecordMaxMps) {
            show("! 沒有記：車子還在動，停穩再記");
        } else if (testRpm <= 0.0) {
            show("! 沒有記：轉速是 0");
        } else {
            AimTarget.RobotState robot = aim.getRobot();
            double[] point = turret.getTarget().getPoint();
            Shot shot = add(aim.getAlliance(), aim.getHalf(),
                    robot.xInches, robot.yInches, Math.toDegrees(robot.headingRad),
                    point[0], point[1], testRpm, flywheel.getCurrentRpm());
            show(String.format("記下第 %d 號：%.0f cm，%.0f RPM", shot.id, shot.getDistanceCm(), testRpm));
        }
    }

    /** 有人在網頁上把車子擺到真正的位置了 */
    public void markPlaced() {
        placed = true;
    }

    /** ! 只跑手動時程式以為車子在 TeleOpStartConstants，沒有真的擺在那裡的話，記下來的位置全部是錯的 */
    private boolean isPlaceKnown() {
        return placed || swerve.wasStartPoseFromAuto()
                || TeleOpStartConstants.kStartXInches != 0.0 || TeleOpStartConstants.kStartYInches != 0.0;
    }

    /** 2-4 把算出來的換上去，離開實測，馬上試射（還沒有寫進程式） */
    public boolean apply() {
        if (!fit.problem.isEmpty()) {
            show("! 還不能套用：" + fit.problem);
            return false;
        }
        Flywheel.setTable(side, fit.tableInches, fit.tableRpm);
        Flywheel.setRpmOffset(0.0);
        setTesting(false);
        show("套用了：開到別的位置射射看，轉速會自己算");
        return true;
    }

    /** true = 現在用的就是算出來的這一組 */
    public boolean isApplied() {
        return !testing && fit.problem.isEmpty() && Flywheel.getRpmOffset() == 0.0
                && Flywheel.isTable(side, fit.tableInches, fit.tableRpm);
    }

    /** true = 裝在車上的程式（常數檔編譯進來的值）就是這一組，不用再重新安裝 */
    public boolean isInstalled() {
        return fit.problem.isEmpty() && FlywheelConstants.kRpmOffset == 0.0
                && Arrays.equals(constantInches(side), fit.tableInches) && Arrays.equals(constantRpm(side), fit.tableRpm);
    }

    /** 2-5 沒有滑桿的轉速表放回常數檔的值 */
    public static void resetToConstants() {
        for (int side = Flywheel.kSingle; side <= Flywheel.kPairB; side++) {
            Flywheel.setTable(side, constantInches(side), constantRpm(side));
        }
    }

    private static double[] constantInches(int side) {
        return side == Flywheel.kSingle ? FlywheelConstants.kDistanceInches
                : side == Flywheel.kPairA ? FlywheelConstants.kPairADistanceInches : FlywheelConstants.kSecondDistanceInches;
    }

    private static double[] constantRpm(int side) {
        return side == Flywheel.kSingle ? FlywheelConstants.kRpm
                : side == Flywheel.kPairA ? FlywheelConstants.kPairARpm : FlywheelConstants.kSecondRpm;
    }

    /** 2-6 車子在這裡，算出來要幾 RPM；還不能算時是 NaN */
    public double fitHere() {
        if (!fit.problem.isEmpty()) return Double.NaN;
        Pose2d pose = swerve.getPose();
        AimTarget.RobotState robot = new AimTarget.RobotState(DistanceUnit.METER.toInches(pose.getX()),
                DistanceUnit.METER.toInches(pose.getY()), pose.getHeading());
        int half = AimTarget.pickHalf(robot.xInches, aim.getHalf());
        double inches = distanceInches(aim.getAlliance(), half, robot);
        return Flywheel.rpmForDistance(fit.tableInches, fit.tableRpm, inches) + angleRpm(aim.getAlliance(), half, robot);
    }

    /** 記錄或說明有變時呼叫一次：重新算，交給網頁 */
    public void show(String note) {
        this.note = note;
        fit = fit();
        LiveTune.show("shots", toJson(note, fit));
    }

    // =====================================================================
    // 3. 記錄與整理
    // =====================================================================

    /** 記一筆（長度 in、角度 deg，場地座標） */
    public Shot add(Alliance alliance, int half, double xInches, double yInches, double headingDeg,
                    double aimXInches, double aimYInches, double rpm, double actualRpm) {
        int id = 1;
        for (Shot shot : shots) id = Math.max(id, shot.id + 1);
        for (Shot shot : removed) id = Math.max(id, shot.id + 1);
        Shot shot = new Shot(config, id, System.currentTimeMillis(), alliance, half, xInches, yInches, headingDeg,
                aimXInches, aimYInches, rpm, actualRpm);
        shots.add(shot);
        save();
        return shot;
    }

    public void remove(int id) {
        for (int i = 0; i < shots.size(); i++) {
            if (shots.get(i).id != id) continue;
            removed.add(shots.remove(i));
            save();
            return;
        }
    }

    /** 拿回最後刪掉的一筆 */
    public void undo() {
        if (removed.isEmpty()) return;
        shots.add(removed.remove(removed.size() - 1));
        shots.sort((a, b) -> Integer.compare(a.id, b.id));
        save();
    }

    /** 全部重新開始 */
    public void clear() {
        if (shots.isEmpty()) return;
        if (!keepOldFile()) return;
        shots.clear();
        removed.clear();
        save();
    }

    public int size() {
        return shots.size();
    }

    public List<Shot> getShots() {
        return shots;
    }

    public String getProblem() {
        return problem;
    }

    // =====================================================================
    // 4. 存檔
    // =====================================================================

    // ! Control Hub 是 Android 7.1，沒有 java.nio.file.Files，只能用 java.io.File

    private void load() {
        File file = file(""), half = file(".tmp");
        if (!file.exists() && half.exists()) file = half;
        if (!file.exists()) return;
        int bad = 0;
        try (BufferedReader reader = new BufferedReader(
                new InputStreamReader(new FileInputStream(file), StandardCharsets.UTF_8))) {
            reader.readLine();   // 標題
            for (String line = reader.readLine(); line != null; line = reader.readLine()) {
                if (line.trim().isEmpty()) continue;
                try {
                    shots.add(Shot.parse(config, line));
                } catch (RuntimeException e) {
                    bad++;
                }
            }
        } catch (IOException e) {
            bad++;
            RobotLog.ee("ShotLog", e, "讀不到實測記錄");
        }
        // ! 有看不懂的就先把原檔留著，之後存檔才不會把它蓋掉
        if (bad > 0 && keepOldFile()) problem = "有 " + bad + " 筆看不懂，原本的檔案另外留著";
    }

    private File file(String suffix) {
        return new File(folder, kFileNames[side] + ".csv" + suffix);
    }

    /** 現在的檔案改名（加上時間） */
    private boolean keepOldFile() {
        File file = file("");
        File old = new File(folder, kFileNames[side] + "_" + System.currentTimeMillis() + ".csv");
        if (!file.exists() || file.renameTo(old)) return true;
        problem = "舊的記錄檔改不了名，沒有清掉";
        return false;
    }

    /** 先寫到另一個檔再換過去：寫到一半斷電，舊的還在 */
    private void save() {
        File file = file(""), next = file(".tmp");
        problem = "";
        folder.mkdirs();
        try (Writer writer = new OutputStreamWriter(new FileOutputStream(next), StandardCharsets.UTF_8)) {
            writer.write(kHeader + "\n");
            for (Shot shot : shots) writer.write(shot.toCsv() + "\n");
        } catch (IOException e) {
            problem = "存不進去，關掉程式就會不見：" + e.getMessage();
            return;
        }
        if (file.exists() && !file.delete() || !next.renameTo(file)) problem = "存檔換不過去，關掉程式就會不見";
    }

    // =====================================================================
    // 5. 算轉速表
    // =====================================================================

    public Fit fit() {
        Fit fit = new Fit();
        int count = shots.size();
        fit.inches = new double[count];
        fit.offRpm = new double[count];
        Arrays.fill(fit.offRpm, Double.NaN);
        double[] baseRpm = new double[count];   // 扣掉角度修正後的轉速，距離表用這個算
        for (int i = 0; i < count; i++) {
            Shot shot = shots.get(i);
            baseRpm[i] = shot.rpm - angleRpm(shot.alliance, shot.half, shot.robot);
            // ! 距離要量到比賽時會瞄的那一點，不是試射時瞄的點，比賽時才會查到一樣的轉速
            fit.inches[i] = distanceInches(shot.alliance, shot.half, shot.robot);
        }
        double[][] table = tableOf(fit.inches, baseRpm, -1);
        if (count < kMinShots) {
            fit.problem = count == 0 ? "還沒有記錄" : "再到最遠（或最近）的位置記 1 筆就能算";
        } else if (toCm(table[0][table[0].length - 1] - table[0][0]) < kMinSpreadCm) {
            fit.problem = "距離都太接近，換遠一點或近一點再記";
        }
        if (!fit.problem.isEmpty()) return fit;
        fit.tableInches = table[0];
        fit.tableRpm = table[1];

        fit.hint = physicsHint(fit.tableInches, fit.tableRpm, aim == null ? AimConstants.kBallFlightSec : aim.getFlightSec());

        // 5-1 每一筆拿掉一次，用其他的猜它：頭尾那兩格沒有兩邊可以猜，不算
        for (int i = 0; i < count; i++) {
            double[][] others = tableOf(fit.inches, baseRpm, i);
            double at = fit.inches[i];
            if (others[0].length < 2 || at < others[0][0] || at > others[0][others[0].length - 1]) continue;
            fit.offRpm[i] = baseRpm[i] - Flywheel.rpmForDistance(others[0], others[1], at);
        }
        return fit;
    }

    /**
     * 最近、最遠兩筆合不合理：不管空氣阻力時，(距離 ÷ 轉速)² 是一條往上的直線，
     * 斜率與高度再加上飛行時間，可以推回出球角度與籃框比出口高多少，拿來跟實車比
     * ! 推回來的是「等效」值：球有旋轉、有阻力，跟量角器差幾度是正常的
     */
    public static String physicsHint(double[] inches, double[] rpm, double flightSec) {
        int last = inches.length - 1;
        double near = Math.pow(inches[0] / rpm[0], 2), far = Math.pow(inches[last] / rpm[last], 2);
        double slope = (far - near) / (inches[last] - inches[0]), start = near - slope * inches[0];
        if (slope <= 0.0) return "! 遠的轉速高得不合理：同一個角度射不出這兩筆，其中一筆要重量";
        double easiest = -2.0 * start / slope;   // 轉速最低的距離，再近反而要更快
        String steep = inches[0] < easiest * 0.9 ? "! 最近那筆太近，球可能還在往上飛就碰到籃框：退到 " + Math.round(toCm(easiest)) + " cm 以外重量。" : "";
        if (!(flightSec > 0.0)) return steep;
        double sample = Math.sqrt(start + slope * AimConstants.kBallFlightInches);   // 那個距離的 距離 ÷ 轉速
        double scale = Math.pow(flightSec / sample, 2) * kGravityInches / 2;
        return steep + String.format(Locale.US, "推回去：出球約 %.0f°，籃框比出口高 %.0f cm。跟實車差很多，就是轉速或飛行時間量錯",
                Math.toDegrees(Math.atan(scale * slope)), toCm(-scale * start));
    }

    /** 記錄照距離排好，很近的併成一格 {距離 in, 轉速 RPM}；skip = 不要用第幾筆 */
    private double[][] tableOf(double[] inches, double[] baseRpm, int skip) {
        List<Integer> order = new ArrayList<>();
        for (int i = 0; i < inches.length; i++) if (i != skip) order.add(i);
        order.sort((a, b) -> Double.compare(inches[a], inches[b]));
        double[] dist = new double[order.size()], rpm = new double[order.size()];
        int size = 0;
        for (int from = 0, to; from < order.size(); from = to) {
            double sumInches = 0.0, sumRpm = 0.0, nearest = inches[order.get(from)];
            for (to = from; to < order.size(); to++) {
                int shot = order.get(to);
                if (toCm(inches[shot] - nearest) > kSameSpotCm) break;
                sumInches += inches[shot];
                sumRpm += baseRpm[shot];
            }
            dist[size] = Math.round(sumInches / (to - from) * 10.0) / 10.0;
            rpm[size++] = Math.round(sumRpm / (to - from));
        }
        return new double[][]{Arrays.copyOf(dist, size), Arrays.copyOf(rpm, size)};
    }

    /** 車子在這裡時，砲台轉軸到瞄準點的距離 (in)，算法跟比賽時一樣 */
    private double distanceInches(Alliance alliance, int half, AimTarget.RobotState robot) {
        double[] point = AimTarget.openingInHalf(alliance, half), pivot = robot.pivot(config);
        // ! 雙點時每座瞄的不是正中央，要跟 AimTarget 用同一點，不然查到的轉速會差幾十 RPM
        double gap = aim == null || side == Flywheel.kSingle ? 0.0 : aim.getPairGapInches();
        if (gap > 0.0) {
            int pairSide = AimTarget.pickSide(point, robot.pivot(TurretConstants.kPairA),
                    robot.pivot(TurretConstants.kPairB), 0, gap);
            point = AimTarget.splitGoal(point, pairSide, gap)[side == Flywheel.kPairA ? 0 : 1];
        }
        return Math.hypot(point[0] - pivot[0], point[1] - pivot[1]);
    }

    /** 車子在這裡時的角度修正 (RPM) */
    private double angleRpm(Alliance alliance, int half, AimTarget.RobotState robot) {
        return Flywheel.angleRpm(side, AimTarget.seenDeg(alliance, half, robot.pivot(config)));
    }

    // =====================================================================
    // 6. 給網頁與 Driver Hub 的資料
    // =====================================================================

    /** 長度 in、角度 deg */
    public JSONObject toJson(String note, Fit fit) {
        try {
            JSONArray list = new JSONArray(), opening = new JSONArray();
            for (int i = 0; i < shots.size(); i++) list.put(shotJson(shots.get(i), fit.inches[i], fit.offRpm[i]));
            for (double[] corner : AimConstants.kOpeningInches) opening.put(numbers(corner));
            JSONObject json = new JSONObject()
                    .put("list", list)
                    .put("opening", opening)
                    .put("canUndo", !removed.isEmpty())
                    .put("side", side == Flywheel.kPairB ? 1 : 0)
                    .put("prefix", side == Flywheel.kSingle ? "" : side == Flywheel.kPairA ? "PairA" : "Second")
                    .put("note", problem.isEmpty() ? note : "! " + problem)
                    .put("problem", fit.problem);
            if (!fit.problem.isEmpty()) return json;
            return json.put("curve", curveJson(fit)).put("hint", fit.hint)
                    .put("tableIn", numbers(fit.tableInches))
                    .put("tableRpm", numbers(fit.tableRpm));
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    /** offRpm = 跟其他筆猜的差多少，NaN = 沒得猜 */
    private static JSONObject shotJson(Shot shot, double inches, double offRpm) throws JSONException {
        JSONObject json = new JSONObject()
                .put("id", shot.id)
                .put("time", shot.timeMs)
                .put("red", shot.alliance == Alliance.RED)
                .put("x", shot.robot.xInches)
                .put("y", shot.robot.yInches)
                .put("deg", shot.headingDeg)
                .put("aimX", shot.aimXInches)
                .put("aimY", shot.aimYInches)
                .put("seen", numbers(shot.seenAim))
                .put("rpm", shot.rpm)
                .put("actual", shot.actualRpm)
                .put("testCm", shot.getDistanceCm())
                .put("cm", toCm(inches))
                .put("angle", AimTarget.seenDeg(shot.alliance, shot.half, shot.pivot))   // 跟角度修正查表用的同一個角度
                .put("doubt", Math.abs(offRpm) > kDoubtRpm);
        return Double.isNaN(offRpm) ? json : json.put("off", offRpm);
    }

    /** 畫曲線用的 41 個點 {距離 cm, RPM} */
    private static JSONArray curveJson(Fit fit) throws JSONException {
        JSONArray curve = new JSONArray();
        double near = fit.tableInches[0], far = fit.tableInches[fit.tableInches.length - 1];
        for (int i = 0; i <= 40; i++) {
            double at = near + (far - near) * i / 40;
            curve.put(new JSONArray().put(toCm(at)).put(Flywheel.rpmForDistance(fit.tableInches, fit.tableRpm, at)));
        }
        return curve;
    }

    /** Driver Hub 上的實測畫面；label = 哪一座（單砲台是空字串） */
    public void addTelemetry(Telemetry telemetry, String label) {
        if (!testing) {
            telemetry.addLine("電腦網頁「調整 → 實測」可以量最近、最遠的轉速，"
                    + label + "已記 " + shots.size() + " 筆");
            if (!note.isEmpty()) telemetry.addLine(note);
            return;
        }
        AimTarget.RobotState robot = aim.getRobot();
        telemetry.addLine("【實測中" + label + "】在電腦網頁記錄、結束");
        telemetry.addData("轉速（十字鍵 上下 100、左右 50）", "%.0f RPM，實際 %.0f", testRpm, flywheel.getCurrentRpm());
        telemetry.addData("車子", "x %.1f  y %.1f cm，車頭 %.0f°，離瞄準點 %.0f cm",
                toCm(robot.xInches), toCm(robot.yInches),
                Math.toDegrees(robot.headingRad), toCm(turret.getTarget().getDistanceInches()));
        telemetry.addData("這裡左右容許", "±%.1f°", aim.getOpeningToleranceDeg());
        telemetry.addData("已記", "%d 筆%s", shots.size(), fit.problem.isEmpty() ? "，可以套用了" : "，" + fit.problem);
        if (!isPlaceKnown()) telemetry.addLine("! 還不知道車子在場地哪裡：先在電腦的場地圖上把車子擺好");
        if (!note.isEmpty()) telemetry.addLine(note);
    }

    private static JSONArray numbers(double[] values) throws JSONException {
        JSONArray list = new JSONArray();
        for (double value : values) list.put(value);
        return list;
    }

    private static double toCm(double inches) {
        return DistanceUnit.INCH.toCm(inches);
    }

    // =====================================================================
    // 7. 內部類別：Shot、Fit
    // =====================================================================

    /** 一筆記錄 */
    public static final class Shot {
        public final int id;
        final long timeMs;
        final Alliance alliance;
        final int half;
        final AimTarget.RobotState robot;      // 車子在哪裡
        final double headingDeg, aimXInches, aimYInches, rpm, actualRpm;
        final double[] pivot;                  // 砲台轉軸在哪裡（in）
        final double[] seenAim;

        Shot(TurretConfig config, int id, long timeMs, Alliance alliance, int half,
             double xInches, double yInches, double headingDeg, double aimXInches, double aimYInches, double rpm, double actualRpm) {
            for (double value : new double[]{xInches, yInches, headingDeg, aimXInches, aimYInches, rpm, actualRpm}) {
                if (Double.isNaN(value) || Double.isInfinite(value)) throw new IllegalArgumentException("不是數字");
            }
            if (half != -1 && half != 1 || rpm <= 0.0) throw new IllegalArgumentException("半場或轉速不對");
            this.id = id;
            this.timeMs = timeMs;
            this.alliance = alliance;
            this.half = half;
            this.headingDeg = headingDeg;
            this.aimXInches = aimXInches;
            this.aimYInches = aimYInches;
            this.rpm = rpm;
            this.actualRpm = actualRpm;
            seenAim = AimTarget.toOpening(alliance, half, aimXInches, aimYInches);
            robot = new AimTarget.RobotState(xInches, yInches, Math.toRadians(headingDeg));
            pivot = robot.pivot(config);
        }

        /** 砲台轉軸到試射時瞄準點的距離 (cm) */
        public double getDistanceCm() {
            return toCm(Math.hypot(aimXInches - pivot[0], aimYInches - pivot[1]));
        }

        String toCsv() {
            return String.format(Locale.US, "%d,%d,%s,%d,%.3f,%.3f,%.2f,%.3f,%.3f,%.0f,%.0f", id, timeMs, alliance, half,
                    robot.xInches, robot.yInches, headingDeg, aimXInches, aimYInches, rpm, actualRpm);
        }

        static Shot parse(TurretConfig config, String line) {
            String[] p = line.trim().split(",");
            return new Shot(config, Integer.parseInt(p[0]), Long.parseLong(p[1]), Alliance.valueOf(p[2]), Integer.parseInt(p[3]),
                    Double.parseDouble(p[4]), Double.parseDouble(p[5]), Double.parseDouble(p[6]), Double.parseDouble(p[7]),
                    Double.parseDouble(p[8]), Double.parseDouble(p[9]), Double.parseDouble(p[10]));
        }
    }

    /** 算出來的結果 */
    public static final class Fit {
        public String problem = "", hint = "";   // hint = 合不合理，! 開頭是有問題
        public double[] tableInches, tableRpm;
        double[] inches, offRpm;               // 每一筆：距離、用其他筆猜差幾 RPM（NaN = 沒得猜）
    }
}
