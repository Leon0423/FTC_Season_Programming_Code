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
 * 實測：在場上試射，把「車子在哪、瞄哪裡、幾 RPM 最好」一筆一筆記下來，再算出
 * ! 只在主迴圈呼叫，沒有給別的執行緒用
 */
public final class ShotLog {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private static final String kFileName = "swerve_shots.csv";
    private static final String kHeader = "id,time_ms,alliance,half,x_in,y_in,heading_deg,aim_x_in,aim_y_in,rpm,actual_rpm";

    // 1-1 小參數（鎖死，不調）
    public static final int kMinShots = 3;                 // 少於這麼多筆不算
    private static final double kMinSpreadCm = 25.0;       // 最近與最遠至少差這麼多
    private static final int kMinLineShots = 6, kMinArcShots = 8;   // 夠多筆才考慮直線、弧線
    private static final double kPathRatio = 0.7;
    private static final double kMinPathCm = 2.0;          // 整條比這短就當作一個點
    private static final double kBetterRatio = 0.9;
    private static final double kDoubtCm = 5.0;            // 瞄準點差這麼多以內都不算記錯
    private static final double kDoubtRpm = 100.0;         // 差這麼多以內都不算記錯
    private static final int kTableSize = 9;
    private static final double kMaxTestRpm = 6000.0;
    private static final double kRpmStep = 25.0;           // 單位 RPM，開始實測時
    private static final double kRecordMaxMps = 0.1;       // 車子比這快就不記

    // 1-2 車上的東西
    private final SwerveSubsystem swerve;
    private final AimTarget aim;
    private final Turret turret;
    private final Flywheel flywheel;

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
        this(AppUtil.FIRST_FOLDER, swerve, aim, turret, flywheel);
    }

    /** 檢查程式用：指定存在哪個資料夾，只能記錄與計算 */
    public ShotLog(File folder) {
        this(folder, null, null, null, null);
    }

    private ShotLog(File folder, SwerveSubsystem swerve, AimTarget aim, Turret turret, Flywheel flywheel) {
        this.folder = folder;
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
        aim.setTesting(on);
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

    /** 轉速和瞄準點都換成算出來的，從這裡開始微調 */
    public void useFit() {
        double[] here = fitHere();
        if (Double.isNaN(here[0])) return;
        double[] seen = AimTarget.toOpening(aim.getAlliance(), getHalf(), here[0], here[1]);
        for (int axis = 0; axis < 2; axis++) AimTarget.setAimOffset(axis, seen[axis]);
        if (!Double.isNaN(here[2])) setTestRpm(Math.rint(here[2]));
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
            Shot shot = add(aim.getAlliance(), aim.getHalf(), robot.xInches, robot.yInches, Math.toDegrees(robot.headingRad),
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
        return placed || swerve.wasStartPoseFromAuto() || TeleOpStartConstants.kStartXInches != 0.0 || TeleOpStartConstants.kStartYInches != 0.0;
    }

    /** 2-4 把算出來的換上去，離開實測，馬上試射（還沒有寫進程式） */
    public boolean apply() {
        if (!fit.problem.isEmpty()) {
            show("! 還不能套用：" + fit.problem);
            return false;
        }
        if (fit.tableRpm != null) {
            Flywheel.setTable(fit.tableInches, fit.tableRpm);
            Flywheel.setRpmOffset(0.0);
        }
        double[] offset = fit.getAimOffset();
        for (int axis = 0; axis < 2; axis++) AimTarget.setAimOffset(axis, offset[axis]);
        AimTarget.setAimPath(fit.getAimPath());
        AimTarget.setAimMode(AimConstants.AimMode.POINT);
        setTesting(false);
        show(fit.tableRpm == null ? "四個籃框的瞄準點套用了，轉速還用原本的（" + fit.rpmProblem + "）"
                : "四個籃框都套用了：開到別的位置射射看，瞄準點和轉速都會自己算");
        return true;
    }

    /** true = 現在用的就是算出來的這一組 */
    public boolean isApplied() {
        return !testing && fit.problem.isEmpty() && AimTarget.getAimMode() == AimConstants.AimMode.POINT
                && Arrays.equals(new double[]{AimTarget.getAimOffset(0), AimTarget.getAimOffset(1)}, fit.getAimOffset())
                && Arrays.equals(AimTarget.getAimPath(), fit.getAimPath())
                && (fit.tableRpm == null || Flywheel.getRpmOffset() == 0.0 && Flywheel.isTable(fit.tableInches, fit.tableRpm));
    }

    /** true = 裝在車上的程式（常數檔編譯進來的值）就是算出來的這一組，不用再重新安裝 */
    public boolean isInstalled() {
        return fit.problem.isEmpty() && AimConstants.kAimMode == AimConstants.AimMode.POINT
                && Arrays.equals(AimConstants.kAimOffsetInches, fit.getAimOffset()) && Arrays.equals(AimConstants.kAimPath, fit.getAimPath())
                && (fit.tableRpm == null || FlywheelConstants.kRpmOffset == 0.0
                && Arrays.equals(FlywheelConstants.kDistanceInches, fit.tableInches) && Arrays.equals(FlywheelConstants.kRpm, fit.tableRpm));
    }

    /** 2-5 沒有滑桿的那兩個（轉速表、瞄準點走的線）放回常數檔的值 */
    public static void resetToConstants() {
        Flywheel.setTable(FlywheelConstants.kDistanceInches, FlywheelConstants.kRpm);
        AimTarget.setAimPath(AimConstants.kAimPath);
    }

    /** 2-6 車子在這裡，算出來要瞄哪一點、幾 RPM {x, y (in), RPM} */
    public double[] fitHere() {
        AimTarget.RobotState robot = new AimTarget.RobotState();
        Pose2d pose = swerve.getPose();
        robot.xInches = DistanceUnit.METER.toInches(pose.getX());
        robot.yInches = DistanceUnit.METER.toInches(pose.getY());
        robot.headingRad = pose.getHeading();
        double[] point = fit.aimFor(aim.getAlliance(), getHalf(), robot.xInches, robot.yInches);
        if (point == null) return new double[]{Double.NaN, Double.NaN, Double.NaN};
        double[] pivot = robot.pivot(turret.getConfig());
        return new double[]{point[0], point[1], fit.rpmFor(toCm(Math.hypot(point[0] - pivot[0], point[1] - pivot[1])))};
    }

    private int getHalf() {
        return AimTarget.pickHalf(DistanceUnit.METER.toInches(swerve.getPose().getX()), aim.getHalf());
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
        Shot shot = new Shot(id, System.currentTimeMillis(), alliance, half, xInches, yInches, headingDeg, aimXInches, aimYInches, rpm, actualRpm);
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
        File file = new File(folder, kFileName), half = new File(folder, kFileName + ".tmp");
        if (!file.exists() && half.exists()) file = half;
        if (!file.exists()) return;
        int bad = 0;
        try (BufferedReader reader = new BufferedReader(new InputStreamReader(new FileInputStream(file), StandardCharsets.UTF_8))) {
            reader.readLine();   // 標題
            for (String line = reader.readLine(); line != null; line = reader.readLine()) {
                if (line.trim().isEmpty()) continue;
                try {
                    shots.add(Shot.parse(line));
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

    /** 現在的檔案改名（加上時間） */
    private boolean keepOldFile() {
        File file = new File(folder, kFileName);
        if (!file.exists() || file.renameTo(new File(folder, "swerve_shots_" + System.currentTimeMillis() + ".csv"))) return true;
        problem = "舊的記錄檔改不了名，沒有清掉";
        return false;
    }

    /** 先寫到另一個檔再換過去：寫到一半斷電，舊的還在 */
    private void save() {
        File file = new File(folder, kFileName), next = new File(folder, kFileName + ".tmp");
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
    // 5. 算瞄準點與轉速
    // =====================================================================

    /** 全部的記錄一起算 */
    public Fit fit() {
        Fit fit = new Fit();
        int count = shots.size();
        if (count < kMinShots) {
            fit.problem = count == 0 ? "還沒有記錄" : "再記 " + (kMinShots - count) + " 筆就能算";
            return fit;
        }
        fit.doubtAim = new boolean[count];
        fit.doubtRpm = new boolean[count];
        fitAim(fit);
        fitRpm(fit);
        return fit;
    }

    /** 5-1 瞄準點：先當作一個點，再試直線、弧線 */
    private void fitAim(Fit fit) {
        int count = shots.size();
        fit.path = Path.of(shots, 0, 0, null);
        fit.aimOffCm = fit.path.guessErrors(shots);
        fit.aimErrorCm = rms(fit.aimOffCm);
        for (int bends = 1; bends <= 2; bends++) {
            if (count < (bends == 1 ? kMinLineShots : kMinArcShots)) break;
            double wanted = kPathRatio * fit.aimErrorCm;
            for (int by = 0; by < 2; by++) {
                Path path = Path.of(shots, bends, by, null);
                if (path == null || path.lengthCm() < kMinPathCm) continue;
                double[] off = path.guessErrors(shots);
                double error = rms(off);
                if (!(error < wanted)) continue;
                wanted = error;
                fit.path = path;
                fit.aimErrorCm = error;
                fit.aimOffCm = off;
            }
        }
        for (int i = 0; i < count && count >= 5; i++) {
            Path others = Path.of(shots, fit.path.bends, fit.path.by, shots.get(i));
            if (others == null) continue;
            double sum = 0.0;
            for (Shot shot : shots) {
                if (shot != shots.get(i)) sum += square(others.offCm(shot));
            }
            if (fit.aimOffCm[i] > Math.max(kDoubtCm, 4.0 * Math.sqrt(sum / (count - 1)))) fit.doubtAim[i] = true;
        }
    }

    /** 5-2 多遠要幾 RPM */
    private void fitRpm(Fit fit) {
        // ! 距離要量到「算出來要瞄的點」，不是試射時瞄的點，比賽時才會查到一樣的轉速
        int count = shots.size();
        double[] cm = new double[count], rpm = new double[count];
        double near = Double.POSITIVE_INFINITY, far = 0.0;
        for (int i = 0; i < count; i++) {
            Shot shot = shots.get(i);
            double[] aim = fit.aimFor(shot.alliance, shot.half, shot.xInches, shot.yInches);
            cm[i] = toCm(Math.hypot(aim[0] - shot.pivot[0], aim[1] - shot.pivot[1]));
            rpm[i] = shot.rpm;
            near = Math.min(near, cm[i]);
            far = Math.max(far, cm[i]);
        }
        fit.distanceCm = cm;
        if (far - near < kMinSpreadCm) {
            fit.rpmProblem = "距離都太接近，換遠一點或近一點再記";
            return;
        }

        for (Curve.Kind kind : Curve.Kind.values()) {
            if (kind != Curve.Kind.LINE && count < 5) break;
            Curve curve = Curve.of(kind, cm, rpm, -1);
            if (curve == null || !curve.worksBetween(near, far)) continue;
            double[] off = new double[count];
            double sum = 0.0;
            for (int i = 0; i < count; i++) {
                Curve others = Curve.of(kind, cm, rpm, i);
                off[i] = rpm[i] - (others == null ? curve : others).at(cm[i]);
                sum += square(off[i]);
            }
            double error = Math.sqrt(sum / count);
            if (Double.isNaN(error) || fit.curve != null && error >= kBetterRatio * fit.rpmError) continue;
            fit.curve = curve;
            fit.rpmError = error;
            fit.offRpm = off;
        }
        if (fit.curve == null) {
            fit.rpmProblem = "這些數字連不成一條線，再記幾個不同的距離";
            return;
        }

        fit.tableInches = new double[kTableSize];
        fit.tableRpm = new double[kTableSize];
        for (int i = 0; i < kTableSize; i++) {
            double at = near + (far - near) * i / (kTableSize - 1);
            fit.tableInches[i] = Math.round(DistanceUnit.CM.toInches(at) * 10.0) / 10.0;
            fit.tableRpm[i] = Math.round(fit.curve.at(at));
        }

        for (int i = 0; i < count && count >= 5; i++) {
            Curve others = Curve.of(fit.curve.kind, cm, rpm, i);
            if (others == null) continue;
            double sum = 0.0;
            for (int k = 0; k < count; k++) if (k != i) sum += square(rpm[k] - others.at(cm[k]));
            if (Math.abs(fit.offRpm[i]) > Math.max(kDoubtRpm, 4.0 * Math.sqrt(sum / (count - 1)))) fit.doubtRpm[i] = true;
        }
    }

    // =====================================================================
    // 6. 給網頁與 Driver Hub 的資料
    // =====================================================================

    /** 長度 in、角度 deg */
    public JSONObject toJson(String note, Fit fit) {
        try {
            JSONArray list = new JSONArray(), opening = new JSONArray();
            for (int i = 0; i < shots.size(); i++) {
                Shot shot = shots.get(i);
                JSONObject one = new JSONObject().put("id", shot.id).put("time", shot.timeMs).put("red", shot.alliance == Alliance.RED)
                        .put("x", shot.xInches).put("y", shot.yInches).put("deg", shot.headingDeg).put("aimX", shot.aimXInches).put("aimY", shot.aimYInches)
                        .put("seen", numbers(shot.seenAim)).put("rpm", shot.rpm).put("actual", shot.actualRpm).put("testCm", shot.getDistanceCm())
                        .put("cm", fit.distanceCm == null ? shot.getDistanceCm() : fit.distanceCm[i]);
                if (fit.path != null) {
                    one.put("doubt", fit.doubtAim[i] || fit.doubtRpm[i]).put("doubtAim", fit.doubtAim[i]).put("doubtRpm", fit.doubtRpm[i])
                            .put("aimOff", fit.aimOffCm[i]);
                }
                if (fit.offRpm != null) one.put("off", fit.offRpm[i]);
                list.put(one);
            }
            for (double[] corner : AimConstants.kOpeningInches) opening.put(numbers(corner));
            JSONObject json = new JSONObject().put("list", list).put("opening", opening).put("canUndo", !removed.isEmpty())
                    .put("note", problem.isEmpty() ? note : "! " + problem).put("problem", fit.problem).put("rpmProblem", fit.rpmProblem);
            if (!fit.problem.isEmpty()) return json;
            json.put("aim", new JSONObject().put("text", fit.describeAim()).put("shape", fit.path.shape()).put("by", fit.path.by).put("line", fit.path.toLine())
                    .put("offset", numbers(fit.getAimOffset())).put("path", numbers(fit.getAimPath())).put("errorCm", fit.aimErrorCm));
            if (fit.curve == null) return json;
            JSONArray curve = new JSONArray();
            double near = DistanceUnit.INCH.toCm(fit.tableInches[0]), far = DistanceUnit.INCH.toCm(fit.tableInches[kTableSize - 1]);
            for (int i = 0; i <= 40; i++) {
                double at = near + (far - near) * i / 40;
                curve.put(new JSONArray().put(at).put(fit.curve.at(at)));
            }
            return json.put("formula", fit.curve.describe()).put("rpmError", fit.rpmError).put("curve", curve)
                    .put("tableIn", numbers(fit.tableInches)).put("tableRpm", numbers(fit.tableRpm));
        } catch (JSONException e) {
            throw new IllegalStateException(e);
        }
    }

    /** Driver Hub 上的實測畫面 */
    public void addTelemetry(Telemetry telemetry) {
        if (!testing) {
            telemetry.addLine("手把 2 按 Y = 開始實測（記轉速與瞄準點），已記 " + shots.size() + " 筆");
            if (!note.isEmpty()) telemetry.addLine(note);
            return;
        }
        AimTarget.RobotState robot = aim.getRobot();
        telemetry.addLine("【實測中】手把 2：Y 結束");
        telemetry.addData("轉速（LB 減 / RB 加）", "%.0f RPM，實際 %.0f", testRpm, flywheel.getCurrentRpm());
        telemetry.addData("瞄準點（十字鍵移）", "離籃框正中央：裡 %.1f  左 %.1f cm", toCm(AimTarget.getAimOffset(0)), toCm(AimTarget.getAimOffset(1)));
        telemetry.addData("車子", "x %.1f  y %.1f cm，車頭 %.0f°，離瞄準點 %.0f cm", toCm(robot.xInches), toCm(robot.yInches),
                Math.toDegrees(robot.headingRad), toCm(turret.getTarget().getDistanceInches()));
        telemetry.addData("已記（A 記這一筆）", "%d 筆", shots.size());
        telemetry.addData("瞄準點落在", fit.problem.isEmpty() ? fit.describeAim() : fit.problem);
        if (!isPlaceKnown()) telemetry.addLine("! 還不知道車子在場地哪裡：先在電腦的場地圖上把車子擺好");
        if (!note.isEmpty()) telemetry.addLine(note);
    }

    private static JSONArray numbers(double[] values) throws JSONException {
        JSONArray list = new JSONArray();
        for (double value : values) list.put(value);
        return list;
    }

    // =====================================================================
    // 7. 內部計算
    // =====================================================================

    /** 平均差多少（平方平均再開根號） */
    private static double rms(double[] errors) {
        double sum = 0.0;
        for (double error : errors) sum += error * error;
        return Math.sqrt(sum / errors.length);
    }

    /** 四捨五入到小數 4 位：套用、寫進程式、比對用的都是同一個數字，才不會因為尾數被當成不一樣 */
    private static double[] rounded(double... values) {
        double[] result = new double[values.length];
        for (int i = 0; i < values.length; i++) result[i] = Math.round(values[i] * 1e4) / 1e4;
        return result;
    }

    /** 最小平方法 */
    private static double[] leastSquares(double[][] basis, double[] wanted, int skip) {
        int size = basis[0].length;
        double[][] rows = new double[size][size + 1];
        for (int k = 0; k < basis.length; k++) {
            if (k == skip) continue;
            for (int i = 0; i < size; i++) {
                for (int j = 0; j < size; j++) rows[i][j] += basis[k][i] * basis[k][j];
                rows[i][size] += basis[k][i] * wanted[k];
            }
        }
        double[] scale = new double[size];
        for (int i = 0; i < size; i++) scale[i] = rows[i][i];
        for (int i = 0; i < size; i++) {
            if (!(rows[i][i] > 1e-6 * scale[i])) return null;
            for (int below = 0; below < size; below++) {
                if (below == i) continue;
                double ratio = rows[below][i] / rows[i][i];
                for (int j = i; j <= size; j++) rows[below][j] -= ratio * rows[i][j];
            }
        }
        double[] answer = new double[size];
        for (int i = 0; i < size; i++) answer[i] = rows[i][size] / rows[i][i];
        return answer;
    }

    private static double square(double value) {
        return value * value;
    }

    private static double toCm(double inches) {
        return DistanceUnit.INCH.toCm(inches);
    }

    // =====================================================================
    // 8. 內部類別：Shot、Fit、Path、Curve
    // =====================================================================

    /** 一筆記錄 */
    public static final class Shot {
        public final int id;
        final long timeMs;
        final Alliance alliance;
        final int half;
        final double xInches, yInches, headingDeg, aimXInches, aimYInches, rpm, actualRpm;
        final double[] pivot;
        final double[] seenRobot, seenAim;

        Shot(int id, long timeMs, Alliance alliance, int half, double xInches, double yInches, double headingDeg,
             double aimXInches, double aimYInches, double rpm, double actualRpm) {
            for (double value : new double[]{xInches, yInches, headingDeg, aimXInches, aimYInches, rpm, actualRpm}) {
                if (Double.isNaN(value) || Double.isInfinite(value)) throw new IllegalArgumentException("不是數字");
            }
            if (half != -1 && half != 1 || rpm <= 0.0) throw new IllegalArgumentException("半場或轉速不對");
            this.id = id;
            this.timeMs = timeMs;
            this.alliance = alliance;
            this.half = half;
            this.xInches = xInches;
            this.yInches = yInches;
            this.headingDeg = headingDeg;
            this.aimXInches = aimXInches;
            this.aimYInches = aimYInches;
            this.rpm = rpm;
            this.actualRpm = actualRpm;
            seenRobot = AimTarget.seenFromOpening(AimTarget.toOpening(alliance, half, xInches, yInches));
            seenAim = AimTarget.toOpening(alliance, half, aimXInches, aimYInches);
            AimTarget.RobotState robot = new AimTarget.RobotState();
            robot.xInches = xInches;
            robot.yInches = yInches;
            robot.headingRad = Math.toRadians(headingDeg);
            pivot = robot.pivot(TurretConstants.kMain);
        }

        /** 砲台轉軸到試射時瞄準點的距離 (cm) */
        public double getDistanceCm() {
            return toCm(Math.hypot(aimXInches - pivot[0], aimYInches - pivot[1]));
        }

        String toCsv() {
            return String.format(Locale.US, "%d,%d,%s,%d,%.3f,%.3f,%.2f,%.3f,%.3f,%.0f,%.0f", id, timeMs, alliance, half,
                    xInches, yInches, headingDeg, aimXInches, aimYInches, rpm, actualRpm);
        }

        static Shot parse(String line) {
            String[] p = line.trim().split(",");
            return new Shot(Integer.parseInt(p[0]), Long.parseLong(p[1]), Alliance.valueOf(p[2]), Integer.parseInt(p[3]),
                    Double.parseDouble(p[4]), Double.parseDouble(p[5]), Double.parseDouble(p[6]), Double.parseDouble(p[7]),
                    Double.parseDouble(p[8]), Double.parseDouble(p[9]), Double.parseDouble(p[10]));
        }
    }

    /** 算出來的結果 */
    public static final class Fit {
        public String problem = "";
        public String rpmProblem = "";
        Path path;                             // 瞄準點落在籃框的哪裡
        public double aimErrorCm;
        double[] aimOffCm;                     // 每一筆各差多少
        public double[] tableInches, tableRpm;
        public double rpmError;
        Curve curve;
        double[] distanceCm, offRpm;
        boolean[] doubtAim, doubtRpm;          // true = 這一筆跟其他的不合

        /** 車子在這裡時算出來要瞄哪一點 {x, y}（場地座標，in），四個籃框都可以 */
        public double[] aimFor(Alliance alliance, int half, double robotXInches, double robotYInches) {
            if (path == null) return null;
            double[] goal = AimTarget.goalInHalf(alliance, half, path.middle);
            return Arrays.copyOf(AimTarget.pathAim(alliance, half, goal, path.pack(), robotXInches, robotYInches, 0, 0), 2);
        }

        public double[] getAimOffset() {
            return rounded(path.middle);
        }

        public double[] getAimPath() {
            return rounded(path.pack());
        }

        /** 這個距離要幾 RPM */
        public double rpmFor(double cm) {
            if (curve == null) return Double.NaN;
            double near = toCm(tableInches[0]), far = toCm(tableInches[kTableSize - 1]);
            return curve.at(Math.max(near, Math.min(far, cm)));
        }

        /** 一句話說明瞄準點落在哪裡 */
        public String describeAim() {
            if (path.shape().equals("點")) {
                int more = kMinLineShots - aimOffCm.length;
                return more > 0 ? "先當作一個點；再記 " + more + " 筆，才看得出是不是一條線" : "一個點：車子在哪裡都瞄同一點";
            }
            double[] from = path.at(-1.0), to = path.at(1.0);
            double in = to[0] - from[0], left = to[1] - from[1], size = Math.hypot(in, left);
            String text = String.format(Locale.US, "一條%s，長 %.0f cm：", path.shape(), path.lengthCm());
            if (toCm(size) < 0.5 * path.lengthCm()) return text + (path.by == 0 ? "車子在正前方和兩邊，要瞄不同的地方" : "中間的距離和遠近兩端，要瞄不同的地方");
            text += path.by == 0 ? "車子越往左開，瞄得越往" : "車子離得越遠，瞄得越往";
            if (Math.abs(left) > 0.3 * size) text += left > 0 ? "左" : "右";
            if (Math.abs(in) > 0.3 * size) text += (Math.abs(left) > 0.3 * size ? "、" : "") + (in > 0 ? "裡面" : "外面");
            return text;
        }
    }

    /** 瞄準點在籃框裡走的路：0 次 = 一個點、1 次 = 直線、2 次 = 弧線 */
    static final class Path {
        final int bends, by;
        final double center, reach;            // 量過的範圍：中間值、一半（deg 或 in）
        final double[] middle = new double[2];       // 路徑中間那一點，四個籃框共用
        final double[][] move = new double[2][2];

        private Path(int bends, int by, double center, double reach) {
            this.bends = bends;
            this.by = by;
            this.center = center;
            this.reach = reach;
        }

        /** 用 skip 以外的記錄算 */
        static Path of(List<Shot> shots, int bends, int by, Shot skip) {
            double low = Double.POSITIVE_INFINITY, high = Double.NEGATIVE_INFINITY;
            for (Shot shot : shots) {
                low = Math.min(low, shot.seenRobot[by]);
                high = Math.max(high, shot.seenRobot[by]);
            }
            if (bends > 0 && high - low < 1.0) return null;
            Path path = new Path(bends, by, (low + high) / 2.0, bends == 0 ? 1.0 : (high - low) / 2.0);
            double[][] basis = new double[shots.size()][1 + bends];
            double[][] wanted = new double[2][shots.size()];
            for (int i = 0; i < basis.length; i++) {
                Shot shot = shots.get(i);
                double t = (shot.seenRobot[by] - path.center) / path.reach;
                for (int k = 0; k <= bends; k++) basis[i][k] = Math.pow(t, k);
                wanted[0][i] = shot.seenAim[0];
                wanted[1][i] = shot.seenAim[1];
            }
            for (int axis = 0; axis < 2; axis++) {
                double[] k = leastSquares(basis, wanted[axis], shots.indexOf(skip));
                if (k == null) return null;
                path.middle[axis] = k[0];
                for (int i = 0; i < bends; i++) path.move[axis][i] = k[1 + i];
            }
            return path;
        }

        /** t = -1 ~ 1（量過的一端到另一端）時，離中間那一點多遠 */
        double[] at(double t) {
            return new double[]{t * (move[0][0] + move[0][1] * t), t * (move[1][0] + move[1][1] * t)};
        }

        double offCm(Shot shot) {
            double[] at = at(Math.max(-1.0, Math.min(1.0, (shot.seenRobot[by] - center) / reach)));
            return toCm(Math.hypot(middle[0] + at[0] - shot.seenAim[0], middle[1] + at[1] - shot.seenAim[1]));
        }

        /** 每一筆都拿掉一次，用其他的猜它，差幾 cm */
        double[] guessErrors(List<Shot> shots) {
            double[] errors = new double[shots.size()];
            for (int i = 0; i < errors.length; i++) {
                Path others = Path.of(shots, bends, by, shots.get(i));
                errors[i] = others == null ? 1e3 : others.offCm(shots.get(i));
            }
            return errors;
        }

        double lengthCm() {
            double sum = 0.0;
            for (int i = 0; i < 20; i++) {
                double[] a = at(-1.0 + i / 10.0), b = at(-0.9 + i / 10.0);
                sum += Math.hypot(b[0] - a[0], b[1] - a[1]);
            }
            return toCm(sum);
        }

        /** 看形狀，不看幾次：二次的如果幾乎不彎，也叫直線 */
        String shape() {
            if (bends == 0) return "點";
            double[] from = at(-1.0), to = at(1.0);
            double dx = to[0] - from[0], dy = to[1] - from[1], size = Math.hypot(dx, dy), most = 0.0;
            for (int i = 1; i < 20; i++) {
                double[] on = at(-1.0 + i / 10.0);
                double x = on[0] - from[0], y = on[1] - from[1];
                most = Math.max(most, size < 1e-6 ? Math.hypot(x, y) : Math.abs(x * dy - y * dx) / size);
            }
            return toCm(most) < kMinPathCm / 2.0 ? "直線" : "弧線";
        }

        /** 排成 AimConstants.kAimPath 的順序 */
        double[] pack() {
            if (bends == 0) return new double[]{0, 0, 1, 0, 0, 0, 0};   // 一個點：看什麼移都沒有差別
            return new double[]{by, center, reach, move[0][0], move[0][1], move[1][0], move[1][1]};
        }

        JSONArray toLine() throws JSONException {
            JSONArray line = new JSONArray();
            for (int i = 0; i <= (bends == 0 ? 0 : 20); i++) {
                double[] on = at(bends == 0 ? 0.0 : -1.0 + i / 10.0);
                line.put(new JSONArray().put(middle[0] + on[0]).put(middle[1] + on[1]));
            }
            return line;
        }
    }

    /** 距離 d (cm) → 轉速 (RPM) */
    static final class Curve {
        enum Kind {
            LINE,   // a + b·d
            SPIN,
            BOW     // a + b·d + c·d²
        }

        private final Kind kind;
        private final double[] k;

        private Curve(Kind kind, double[] k) {
            this.kind = kind;
            this.k = k;
        }

        static Curve of(Kind kind, double[] cm, double[] rpm, int skip) {
            double[][] basis = new double[cm.length][];
            double[] wanted = new double[cm.length];
            for (int i = 0; i < cm.length; i++) {
                double d = cm[i] / 100.0;
                basis[i] = kind == Kind.LINE ? new double[]{1, d} : new double[]{1, d, d * d};
                wanted[i] = kind == Kind.SPIN ? square(1000.0 * cm[i] / rpm[i]) : rpm[i];
            }
            double[] k = leastSquares(basis, wanted, skip);
            return k == null ? null : new Curve(kind, k);
        }

        double at(double cm) {
            double d = cm / 100.0, sum = k[0] + k[1] * d + (k.length > 2 ? k[2] * d * d : 0.0);
            return kind == Kind.SPIN ? 1000.0 * cm / Math.sqrt(sum) : sum;
        }

        boolean worksBetween(double near, double far) {
            for (int i = 0; i <= 40; i++) if (!(at(near + (far - near) * i / 40) > 0.0)) return false;
            return true;
        }

        String describe() {
            String a = number(k[0]), b = signed(k[1] / 100.0) + " × d", c = k.length > 2 ? signed(k[2] / 1e4) + " × d²" : "";
            return kind == Kind.SPIN ? "RPM = 1000 × d ÷ √(" + a + b + c + ")" : "RPM = " + a + b + c;
        }

        private static String signed(double value) {
            return (value < 0 ? " − " : " + ") + number(Math.abs(value));
        }

        private static String number(double value) {
            double size = Math.abs(value);
            return String.format(Locale.US, size >= 100 ? "%.0f" : size >= 1 ? "%.2f" : "%.5f", value);
        }
    }
}
