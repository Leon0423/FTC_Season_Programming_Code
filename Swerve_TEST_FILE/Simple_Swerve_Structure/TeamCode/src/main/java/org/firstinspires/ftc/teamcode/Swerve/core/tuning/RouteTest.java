package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathBuilder;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower.AutoGains;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathFollower;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.PathSegment;
import org.firstinspires.ftc.teamcode.Swerve.core.auto.SegmentCommand;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 自寫自動 的路線測試：跑的程式跟 Swerve_PoseAuto 完全一樣（同一個 SegmentCommand），調好直接能用
 *
 *   {"gains":{"maxDecelMps2":1.8}, "resetGains":false, "returnToStart":true,
 *    "route":[{"type":"line","xIn":24,"yIn":0,"headingDeg":180,"speedMps":1.2,"pass":false},
 *             {"type":"curve","controlsIn":[[36,0],[0,24]],"xIn":36,"yIn":24},
 *             {"type":"turn","headingDeg":90}]}
 *   gains 只收 5 個：maxAccelMps2、maxDecelMps2、kPTranslation、kPTheta、maxLateralAccelMps2
 *   沒列到的參數維持上一次的值；headingDeg、speedMps、pass 可以不寫
 *
 *   座標：以「開始那一刻的車子」為原點，x 往前、y 往左，角度相對起始車頭（deg，逆時針為正）
 *   路線用 in（跟 Pedro 一樣），量到的位置用 cm（看誤差比較直覺）
 *
 * * 離路徑超過 40 cm，或 1.5 s 量不到移動，會自動停車並說明原因（最常見：里程輪方向填反）
 *
 * 檔案分區：
 *   1. 常數
 *   2. 欄位
 *   3. 建構子
 *   4. 每圈執行
 *   5. 結果 JSON
 *   6. 路線：JSON → PathSegment
 *   7. 內部類別 SegmentStats（一段的統計）
 */
final class RouteTest extends TunerTest {

    // =====================================================================
    // 1. 常數（全部鎖死，不調）
    // =====================================================================

    private static final double kRowSec = 0.04;              // 單位 s：多久記一筆資料
    private static final double kMaxRunSec = 45.0;           // 單位 s：一次測試最長時間
    private static final double kReturnSpeedMps = 0.8;       // 單位 m/s：開回起點的速度
    private static final int kMaxPieces = 12;                // 一條路線最多幾段
    private static final double kMaxOffsetInches = 72.0;     // 單位 in：離起點最遠多少，防止打錯數字
    private static final double kMaxOffPathMeters = 0.4;     // 單位 m：離路徑這麼遠 = 失控（最常見：里程輪方向填反）
    private static final double kNoMoveSec = 1.5;            // 單位 s：叫車子走，卻這麼久量不到移動

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private final JSONArray route;
    private final JSONObject gainsJson;
    private final boolean resetGains, returnToStart;
    private final double[] pathXY;                           // 單位 m：預定路線（起點座標），給網頁先畫出來
    private final List<SegmentCommand> commands = new ArrayList<>();
    private final List<SegmentStats> stats = new ArrayList<>();
    private String gainsText = "{}";                         // 這次實際用的參數
    private Pose2d startPose;
    private int index = 0;                                   // 跑到第幾段
    private double lastRowSec = 0.0;
    private double lastMoveSec = 0.0;                        // 上一次量到車子在移動

    // =====================================================================
    // 3. 建構子
    // =====================================================================

    RouteTest(SwerveTuner host, JSONObject json) throws JSONException {
        super(host, "route", true, json, "tSec,segment,plannedMps,actualMps,lateralCm,headingErrDeg,toEndCm,wheelScale,"
                + "xCm,yCm,headingDeg");
        route = json.optJSONArray("route");
        gainsJson = json.optJSONObject("gains");
        resetGains = json.optBoolean("resetGains", false);
        returnToStart = json.optBoolean("returnToStart", true);
        totalSec = kMaxRunSec;
        // * 先用假的起點試建一次：寫錯的路線或參數馬上回 400，車子完全不會動
        AutoGains trial = AutoGains.defaults();
        applyGains(trial, gainsJson);
        pathXY = PathSegment.outline(buildRoute(route, new Pose2d(0.0, 0.0, 0.0), returnToStart, trial));
    }

    // =====================================================================
    // 4. 每圈執行
    // =====================================================================

    /** 套用參數，從車子現在的位置建路徑 */
    @Override
    void begin() throws JSONException {
        if (resetGains) host.autoGains = AutoGains.defaults();
        applyGains(host.autoGains, gainsJson);
        gainsText = gainsText(host.autoGains);
        host.swerve.setVoltageCompensation(DriveConstants.kAutoVoltageCompensation);
        startPose = host.swerve.getPose();
        commands.addAll(SegmentCommand.createAll(host.swerve,
                buildRoute(route, startPose, returnToStart, host.autoGains), host.autoGains));
        for (int i = 0; i < commands.size(); i++) stats.add(new SegmentStats());
    }

    /** 跑目前這段，做法跟 Swerve_PoseAuto 一樣：到點就接下一段 */
    @Override
    String step(double tSec) {
        SegmentCommand command = commands.get(index);
        if (!command.isStarted()) command.initialize();
        command.execute();

        SegmentStats segmentStats = stats.get(index);
        segmentStats.update(command, host.swerve, host.loopSec);
        if (tSec - lastRowSec >= kRowSec) {
            lastRowSec = tSec;
            segmentStats.updateAcceleration(host.swerve.getSpeedMps(), tSec);
            record(tSec, command.getFollower());
        }
        String problem = findRunaway(command, tSec);
        if (problem != null) return problem;

        if (command.isFinished()) {
            command.end(false);
            index++;
        }
        return null;
    }

    @Override
    boolean isDone() {
        return index >= commands.size();
    }

    private void record(double tSec, PathFollower follower) {
        Pose2d pose = host.swerve.getPose();
        double cos = Math.cos(startPose.getHeading()), sin = Math.sin(startPose.getHeading());
        double dx = pose.getX() - startPose.getX(), dy = pose.getY() - startPose.getY();
        addRow(tSec, index + 1, follower.getPlannedMps(), host.swerve.getSpeedMps(),
                DistanceUnit.METER.toCm(follower.getLateralErrorMeters()),
                Math.toDegrees(follower.getHeadingTrackErrorRad()),
                DistanceUnit.METER.toCm(follower.getDistanceToEndMeters()), host.swerve.getLastDriveScale(),
                DistanceUnit.METER.toCm(dx * cos + dy * sin), DistanceUnit.METER.toCm(-dx * sin + dy * cos),
                Math.toDegrees(pose.getHeading() - startPose.getHeading()));
    }

    /** 車子沒有照路徑走就回傳原因，正常回傳 null */
    private String findRunaway(SegmentCommand command, double tSec) {
        PathFollower follower = command.getFollower();
        // * 沿路徑剩多遠，離終點的直線距離就不會超過多遠；超過 = 離開路徑了
        if (follower.getDistanceToEndMeters() > follower.getRemainingMeters() + kMaxOffPathMeters
                || Math.abs(follower.getLateralErrorMeters()) > kMaxOffPathMeters) {
            return "離路徑超過 40 cm，已停車：回到「里程計方向」那一步";
        }
        // * 離終點 20 cm 內不檢查：P 太小時本來就會停在終點前幾 cm，那是要看的調參結果，不是故障
        if (command.segment.isTurn() || follower.getDistanceToEndMeters() < 0.2 || host.swerve.getSpeedMps() > 0.05) {
            lastMoveSec = tSec;
        }
        if (tSec - lastMoveSec > kNoMoveSec) return "量不到車子在移動，已停車：被擋住，或里程輪沒碰到地";
        if (follower.getResult() == PathFollower.Result.SEGMENT_TIMEOUT && follower.getDistanceToEndMeters() > 0.2) {
            return "這一段走不到終點，已停車";
        }
        return null;
    }

    // =====================================================================
    // 5. 結果 JSON
    // =====================================================================

    @Override
    String launchJson() {
        return String.format(Locale.US, ",\"maxSec\":%.0f,\"pathCm\":", kMaxRunSec) + pathJson();
    }

    @Override
    String gainsJson() {
        return gainsText;
    }

    @Override
    String extraJson() {
        StringBuilder sb = new StringBuilder(",\"pathCm\":").append(pathJson()).append(",\"segments\":[");
        for (int i = 0; i < stats.size() && commands.get(i).isStarted(); i++) {
            boolean isReturn = returnToStart && i == stats.size() - 1;
            sb.append(i == 0 ? "" : ",").append(stats.get(i).toJson(commands.get(i), isReturn));
        }
        return sb.append(']').toString();
    }

    private String pathJson() {
        StringBuilder sb = new StringBuilder("[");
        for (int i = 0; i + 1 < pathXY.length; i += 2) {
            sb.append(i == 0 ? "" : ",").append(String.format(Locale.US, "[%.1f,%.1f]",
                    DistanceUnit.METER.toCm(pathXY[i]), DistanceUnit.METER.toCm(pathXY[i + 1])));
        }
        return sb.append(']').toString();
    }

    static String gainsText(AutoGains g) {
        return "{" + gainsFields(g) + "}";
    }

    static String gainsFields(AutoGains g) {
        return String.format(Locale.US, "\"maxAccelMps2\":%.3f,\"maxDecelMps2\":%.3f,\"kPTranslation\":%.3f,"
                        + "\"kPTheta\":%.3f,\"maxLateralAccelMps2\":%.3f",
                g.maxAccelMps2, g.maxDecelMps2, g.kPTranslation, g.kPTheta, g.maxLateralAccelMps2);
    }

    // =====================================================================
    // 6. 路線：JSON → PathSegment
    // =====================================================================

    /** 把 JSON 裡有列到的參數填進 target */
    static void applyGains(AutoGains target, JSONObject json) {
        if (json == null) return;
        target.maxAccelMps2 = readRange(json, "maxAccelMps2", 0.5, 5.0, target.maxAccelMps2);
        target.maxDecelMps2 = readRange(json, "maxDecelMps2", 0.5, 5.0, target.maxDecelMps2);
        target.kPTranslation = readRange(json, "kPTranslation", 1.0, 12.0, target.kPTranslation);
        target.kPTheta = readRange(json, "kPTheta", 1.0, 12.0, target.kPTheta);
        target.maxLateralAccelMps2 = readRange(json, "maxLateralAccelMps2", 0.5, 5.0, target.maxLateralAccelMps2);
    }

    /** 車子座標的路線 → 場地座標的 PathSegment；內容有錯會丟例外（HTTP 回 400） */
    private static List<PathSegment> buildRoute(JSONArray route, Pose2d start, boolean returnToStart,
                                                AutoGains gains) throws JSONException {
        if (route == null || route.length() == 0 || route.length() > kMaxPieces) {
            throw new IllegalArgumentException("route 要有 1 ~ " + kMaxPieces + " 段");
        }
        double startX = DistanceUnit.METER.toInches(start.getX());
        double startY = DistanceUnit.METER.toInches(start.getY());
        double startDeg = Math.toDegrees(start.getHeading());
        PathBuilder builder = new PathBuilder(startX, startY, startDeg, gains);

        for (int i = 0; i < route.length(); i++) {
            JSONObject piece = route.getJSONObject(i);
            String type = piece.optString("type", "line");
            // 6-1 形狀
            if (type.equals("turn")) {
                builder.turn(startDeg + readRange(piece, "headingDeg", -180.0, 180.0, 0.0));
                continue;
            }
            double[] end = toField(piece.getDouble("xIn"), piece.getDouble("yIn"), start);
            if (type.equals("line")) {
                builder.line(end[0], end[1]);
            } else if (type.equals("curve")) {
                JSONArray points = piece.getJSONArray("controlsIn");
                double[][] controls = new double[points.length()][];
                for (int k = 0; k < controls.length; k++) {
                    controls[k] = toField(points.getJSONArray(k).getDouble(0), points.getJSONArray(k).getDouble(1), start);
                }
                builder.curve(controls, end[0], end[1]);
            } else {
                throw new IllegalArgumentException("type 只能是 line、curve、turn，不能是 " + type);
            }
            // 6-2 朝向、速度、要不要停車
            if (piece.has("headingDeg")) builder.heading(startDeg + readRange(piece, "headingDeg", -180.0, 180.0, 0.0));
            // * 超過這台車的極速就用極速跑，不報錯：網頁的測試路線速度是固定的，慢的車也要能跑
            builder.speed(Math.min(DriveConstants.kMaxAchievableSpeedMps,
                    readRange(piece, "speedMps", 0.1, 5.0, AutoConstants.kDefaultSegmentSpeedMps)));
            if (piece.optBoolean("pass", false)) builder.passThrough();
        }
        if (returnToStart) builder.line(startX, startY, startDeg, kReturnSpeedMps);
        return builder.build();
    }

    /** 車子座標 (in) → 場地座標 (in) */
    private static double[] toField(double forwardInches, double leftInches, Pose2d start) {
        if (!(Math.hypot(forwardInches, leftInches) <= kMaxOffsetInches)) {
            throw new IllegalArgumentException("離起點不能超過 " + kMaxOffsetInches + " in");
        }
        double cos = Math.cos(start.getHeading()), sin = Math.sin(start.getHeading());
        return new double[]{
                DistanceUnit.METER.toInches(start.getX()) + forwardInches * cos - leftInches * sin,
                DistanceUnit.METER.toInches(start.getY()) + forwardInches * sin + leftInches * cos};
    }

    // =====================================================================
    // 7. 內部類別
    // =====================================================================

    /** 一段的統計 */
    private static final class SegmentStats {
        private double overshootMeters = 0.0;         // 沿終點方向衝過頭多少
        private double headingOvershootRad = 0.0;     // 車頭轉過頭多少
        private double maxLateralMeters = 0.0;        // 離路徑最遠多少
        private double maxSpeedMps = 0.0;
        private double maxAccelMps2 = 0.0, maxDecelMps2 = 0.0;
        private double lastSpeedMps = 0.0, lastTimeSec = -1.0;
        private double firstHeadingErrorRad = 0.0;
        private double loopSumSec = 0.0, maxLoopSec = 0.0;
        private int loopCount = 0;

        void update(SegmentCommand command, SwerveSubsystem swerve, double loopSec) {
            // 7-1 位置過頭：（現在 − 終點）投影到終點的行進方向，正的 = 超過
            PathSegment segment = command.segment;
            PathFollower follower = command.getFollower();
            if (!segment.isTurn()) {
                double endRad = segment.path.getEndTangentRad();
                double past = (swerve.getPose().getX() - segment.targetPose.getX()) * Math.cos(endRad)
                        + (swerve.getPose().getY() - segment.targetPose.getY()) * Math.sin(endRad);
                overshootMeters = Math.max(overshootMeters, past);
            }
            // 7-2 朝向過頭：誤差變成跟一開始相反的方向
            double headingErrorRad = follower.getHeadingErrorRad();
            if (loopCount == 0) firstHeadingErrorRad = headingErrorRad;
            if (Math.abs(firstHeadingErrorRad) > AutoConstants.kHeadingToleranceRad) {
                headingOvershootRad = Math.max(headingOvershootRad, -Math.signum(firstHeadingErrorRad) * headingErrorRad);
            }
            // 7-3 其他最大值
            maxLateralMeters = Math.max(maxLateralMeters, Math.abs(follower.getLateralErrorMeters()));
            maxSpeedMps = Math.max(maxSpeedMps, swerve.getSpeedMps());
            maxLoopSec = Math.max(maxLoopSec, loopSec);
            loopSumSec += loopSec;
            loopCount++;
        }

        /** 每 kRowSec 用兩筆車速相減算加速度（每圈都算的話雜訊太大） */
        void updateAcceleration(double speedMps, double tSec) {
            if (lastTimeSec >= 0.0) {
                double accel = (speedMps - lastSpeedMps) / (tSec - lastTimeSec);
                maxAccelMps2 = Math.max(maxAccelMps2, accel);
                maxDecelMps2 = Math.max(maxDecelMps2, -accel);
            }
            lastSpeedMps = speedMps;
            lastTimeSec = tSec;
        }

        String toJson(SegmentCommand command, boolean isReturn) {
            PathFollower follower = command.getFollower();
            return String.format(Locale.US, "{\"label\":%s,\"isReturn\":%b,\"result\":\"%s\",\"timeSec\":%.2f,"
                            + "\"finalCm\":%.2f,\"finalDeg\":%.2f,\"overshootCm\":%.2f,\"overshootDeg\":%.2f,"
                            + "\"maxLateralCm\":%.2f,\"maxSpeedMps\":%.2f,\"maxAccelMps2\":%.2f,\"maxDecelMps2\":%.2f,"
                            + "\"avgLoopMs\":%.1f,\"maxLoopMs\":%.1f}",
                    TunerHttpServer.quote(command.segment.label), isReturn, follower.getResult(),
                    follower.getElapsedSec(), DistanceUnit.METER.toCm(follower.getDistanceToEndMeters()),
                    Math.toDegrees(follower.getHeadingErrorRad()), DistanceUnit.METER.toCm(overshootMeters),
                    Math.toDegrees(headingOvershootRad), DistanceUnit.METER.toCm(maxLateralMeters), maxSpeedMps,
                    maxAccelMps2, maxDecelMps2, 1000.0 * loopSumSec / Math.max(1, loopCount), 1000.0 * maxLoopSec);
        }
    }
}
