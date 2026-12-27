package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import org.json.JSONObject;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveMath.Pose2d;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.Swerve.pedro.PedroConstants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Pedro 的三種測試：底盤、演算法跟 Swerve_Autonomous 用同一份 PedroConstants
 *   Hold   目標突然移開 6 in、轉開 40°，看車子回得來嗎（代替用手推歪）
 *   Run    直線或曲線來回跑，記下每一趟的時間、誤差、離路線最遠多少；
 *          recover = 每一趟都故意從偏掉、歪掉的地方出發，比較 Foresight 選項用
 *   Dash   全速衝再滑行，量最高速與自然減速度；reverse = 倒著衝回來
 *   Brake  幾種速度各煞一次，量前進與旋轉的煞車距離
 *
 * 座標：以「開始那一刻的車子」為原點，x 往前、y 往左，單位 in / deg（跟 Pedro 一樣）
 *
 * 檔案分區：
 *   1. 共同：建立 Follower、定位
 *   2. Hold
 *   3. Run
 *   4. Dash
 *   5. Brake
 */
final class PedroTests {

    // =====================================================================
    // 1. 共同：建立 Follower、定位
    // =====================================================================

    private static final double kRowSec = 0.04;              // 單位 s：多久記一筆（鎖死，不調）
    private static final double kLostInches = 16.0;          // 單位 in：離目標或路線這麼遠 = 失控

    private PedroTests() {
    }

    private static Drivetrain createDrivetrain(SwerveTuner host) {
        return PedroConstants.createDrivetrain(host.hardwareMap, host.modules);
    }

    private static Follower createFollower(SwerveTuner host) {
        host.pedro.ksPower = host.getKsPower();
        return new Follower(new SubsystemLocalizer(host.swerve), createDrivetrain(host),
                PedroConstants.createAlgorithm(host.pedro));
    }

    /** 這一次用的修正力道 */
    private static String pedroGainsJson(double translationP, double headingP) {
        return String.format(Locale.US, "{\"kTranslationP\":%.3f,\"kHeadingP\":%.3f}", translationP, headingP);
    }

    /**
     * 直直衝的時候把車頭拉回 0° 的功率（鎖死，不調）
     * ! 不能用 3-1 的朝向 P：全速時輪子轉向跟不上，車頭會越擺越大，煞車後整台車歪出去 70°
     */
    private static double holdStraight(Localizer localizer) {
        double errorRad = Angle.normalizeSigned(localizer.pose().heading());
        return SwerveMath.clamp(-1.2 * errorRad - 0.12 * localizer.velocity().omega, -0.3, 0.3);
    }

    private static double degrees(double rad) {
        return Math.toDegrees(Angle.normalizeSigned(rad));
    }

    /**
     * 把 SwerveSubsystem 讀到的位置轉給 Pedro
     * * 主迴圈每圈已經讀過一次 Pinpoint，這裡只換算單位與原點，不會多一次通訊
     */
    private static final class SubsystemLocalizer implements Localizer {
        private final SwerveSubsystem swerve;
        private final Pose2d origin;

        SubsystemLocalizer(SwerveSubsystem swerve) {
            this.swerve = swerve;
            origin = swerve.getPose();
        }

        @Override
        public MotionState state() {
            Pose2d pose = swerve.getPose();
            double cos = Math.cos(origin.getHeading()), sin = Math.sin(origin.getHeading());
            double dx = DistanceUnit.METER.toInches(pose.getX() - origin.getX());
            double dy = DistanceUnit.METER.toInches(pose.getY() - origin.getY());
            double vx = DistanceUnit.METER.toInches(swerve.getVelXMps());
            double vy = DistanceUnit.METER.toInches(swerve.getVelYMps());
            return MotionState.ofVelocity(
                    new Pose(dx * cos + dy * sin, -dx * sin + dy * cos,
                            Angle.normalizeSigned(pose.getHeading() - origin.getHeading())),
                    new Velocity(vx * cos + vy * sin, -vx * sin + vy * cos, swerve.getVelOmegaRadPerSec()));
        }

        @Override
        public void update() {
            // 主迴圈的 swerve.periodic() 已經讀過了
        }

        @Override
        public void setPose(Pose pose) {
            throw new UnsupportedOperationException("調參時原點固定在起點，不能重設位置");
        }

        @Override
        public void reset() {
            // 原點固定在起點
        }
    }

    // =====================================================================
    // 2. Hold：目標突然移開，看車子回不回得來
    // =====================================================================

    static final class Hold extends TunerTest {
        // 2-1 每個目標 { 往前 in, 車頭 deg }，各停 kHoldSec 秒（鎖死，不調）
        private static final double[][] kTargets = {{0, 0}, {6, 0}, {0, 0}, {0, 40}, {0, 0}};
        private static final double kFirstSec = 0.4;             // 單位 s：第一個目標只是準備
        private static final double kHoldSec = 1.8;              // 單位 s

        private double translationP, headingP;   // 這次測試真正用的值（begin() 才讀）
        private Follower follower;
        private int current = -1;
        private double lastRowSec = -1.0;

        Hold(SwerveTuner host, JSONObject json) {
            super(host, "pedroHold", true, json, "tSec,event,xIn,yIn,headingDeg,targetXIn,targetDeg");
            totalSec = kFirstSec + (kTargets.length - 1) * kHoldSec;
        }

        @Override
        void begin() {
            translationP = host.pedro.translationP;
            headingP = host.pedro.headingP;
            follower = createFollower(host);
        }

        @Override
        String step(double tSec) {
            int index = tSec < kFirstSec ? 0
                    : Math.min(kTargets.length - 1, 1 + (int) ((tSec - kFirstSec) / kHoldSec));
            double[] target = kTargets[index];
            boolean changed = index != current;
            if (changed) follower.hold(new Pose(target[0], 0.0, Math.toRadians(target[1])));
            current = index;
            follower.update(host.loopSec);

            Pose pose = follower.pose();
            if (Math.hypot(pose.x() - target[0], pose.y()) > kLostInches) {
                return "車子越修越遠，已停車：檢查里程計方向與驅動馬達方向";
            }
            if (changed || tSec - lastRowSec >= kRowSec / 2.0) {
                lastRowSec = tSec;
                addRow(tSec, index, pose.x(), pose.y(), degrees(pose.heading()), target[0], target[1]);
            }
            return null;
        }

        @Override
        String gainsJson() {
            return pedroGainsJson(translationP, headingP);
        }

        @Override
        String extraJson() {
            return String.format(Locale.US, ",\"firstSec\":%.2f,\"holdSec\":%.2f", kFirstSec, kHoldSec);
        }
    }

    // =====================================================================
    // 3. Run：直線或曲線來回
    // =====================================================================

    /**
     * {"shape":"line"、"curve" 或 "recover", "distanceIn":24, "legs":6}
     * 可以另外加 Foresight 選項（只影響這一次測試，不寫 = 用 PedroConstants 3-1-1）：
     *   "pedroHeadingDriveRatio":0.5, "pedroBrakeAtEnd":true, "pedroTranslationToleranceIn":2.5,
     *   "pedroHeadingToleranceDeg":11.25, "pedroCosineScale":false
     */
    static final class Run extends TunerTest {
        private static final double kPauseSec = 0.6;             // 單位 s：到點後停多久再走下一趟（鎖死，不調）

        // 3-0 recover：路線故意離車子這麼遠、歪這麼多（鎖死，不調）
        // * 走得很準時這五個選項幾乎沒有作用，要偏超過容許值的 2 倍才比得出差別
        private static final double kRecoverOffsetIn = 6.0;      // 單位 in
        private static final double kRecoverTurnDeg = 45.0;      // 單位 deg
        private static final double kOnPathIn = 1.0;             // 單位 in：離路線這麼近，而且
        private static final double kOnPathRad = Math.toRadians(5.0);   // 車頭差這麼少，才算回到路線上

        private final boolean isCurve;
        private final double headingDriveRatio, translationToleranceIn, headingToleranceRad;
        private final boolean brakeAtEnd, cosineScale;
        private final double distanceIn;
        private final int legs;
        private double translationP, headingP;   // 這次測試真正用的值（begin() 才讀）
        private final Path[] paths;                              // { 去, 回 }
        private final List<Leg> done = new ArrayList<>();
        private Follower follower;
        private Leg leg = null;                                  // null = 兩趟之間的休息
        private double legStartSec = 0.0, restStartSec = -kPauseSec, lastRowSec = -1.0;

        Run(SwerveTuner host, JSONObject json) {
            super(host, "pedroRun", true, json, "tSec,leg,xIn,yIn,headingDeg,lateralIn,speedInPerSec,toEndIn");
            isCurve = json.optString("shape", "line").equals("curve");
            distanceIn = readRange(json, "distanceIn", 12.0, 60.0, 24.0);
            legs = (int) readRange(json, "legs", 1.0, 8.0, 6.0);
            // 3-1 路線跟 Pedro 調參網頁的「直線來回」「曲線來回」一樣
            Pose start = Pose.zero(), corner = new Pose(distanceIn, 0, 0);
            Pose end = isCurve ? new Pose(distanceIn, distanceIn, Math.toRadians(90)) : corner;
            paths = isCurve
                    ? new Path[]{curve(start, corner, end).linear(start, end), curve(end, corner, start).linear(end, start)}
                    : json.optString("shape").equals("recover") ? recoverPaths(distanceIn)
                    : new Path[]{line(start, end).constant(0), line(end, start).constant(0)};
            // * 路徑限速（0.7 以上等於沒限），不填就是全速；寫法跟 Swerve_Autonomous 的限速一樣
            double maxPathSpeed = readRange(json, "maxPathSpeed", 0.2, 1.0, 1.0);
            if (maxPathSpeed < 1.0) {
                for (int i = 0; i < 2; i++) paths[i] = paths[i].with(PedroConstants.foresightConfig.maxPathSpeed.at(maxPathSpeed));
            }
            // * 先檢查完選項；begin() 才真的設定
            headingDriveRatio = readRange(json, "pedroHeadingDriveRatio", 0.0, 1.0, PedroConstants.kHeadingDriveRatio);
            translationToleranceIn = readRange(json, "pedroTranslationToleranceIn", 0.5, 12.0, PedroConstants.kTranslationalDeviationToleranceIn);
            headingToleranceRad = Math.toRadians(readRange(json, "pedroHeadingToleranceDeg", 1.0, 90.0, PedroConstants.kHeadingDeviationToleranceDeg));
            brakeAtEnd = json.optBoolean("pedroBrakeAtEnd", PedroConstants.kBrakeAtEnd);
            cosineScale = json.optBoolean("pedroCosineScale", PedroConstants.kCosineScale);
            totalSec = Math.min(kMaxTestSec, legs * (limitSec(paths[0]) + kPauseSec) + 1.0);
        }

        /** 去程與回程左右錯開、車頭差 45°：每一趟出發時都是偏的，不用人去推車 */
        private static Path[] recoverPaths(double distanceIn) {
            double turnRad = Math.toRadians(kRecoverTurnDeg);
            return new Path[]{
                    line(new Pose(0, kRecoverOffsetIn, turnRad), new Pose(distanceIn, kRecoverOffsetIn, turnRad)).constant(turnRad),
                    line(new Pose(distanceIn, 0, 0), Pose.zero()).constant(0)};
        }

        /** 一趟最多跑多久 (s) */
        private static double limitSec(Path path) {
            return 2.0 + path.curve.length() / 10.0;
        }

        @Override
        void begin() {
            translationP = host.pedro.translationP;
            headingP = host.pedro.headingP;
            follower = createFollower(host);
            // * createFollower() 剛設回 3-1-1 的值，這裡才換成這次要比較的
            ForesightConfig config = PedroConstants.foresightConfig;
            config.headingDriveRatio.set(headingDriveRatio);
            config.brakeAtEnd.set(brakeAtEnd);
            config.translationalDeviationTolerance.set(translationToleranceIn);
            config.headingDeviationTolerance.set(headingToleranceRad);
            config.cosineScale.set(cosineScale);
        }

        @Override
        String step(double tSec) {
            // 3-2 休息夠了就開始下一趟
            if (leg == null && tSec - restStartSec > kPauseSec && done.size() < legs) {
                leg = new Leg(paths[done.size() % 2]);
                legStartSec = tSec;
                follower.follow(leg.path);
            }
            follower.update(host.loopSec);

            // 3-3 記錄；離路線太遠就停
            Pose pose = follower.pose();
            boolean busy = follower.isBusy();
            Leg watched = leg != null ? leg : done.isEmpty() ? null : done.get(done.size() - 1);
            double lateralIn = 0.0;
            if (leg != null && busy) {
                Pose closest = follower.closestPose();
                Vector2D away = pose.toVector2D().minus(closest.toVector2D());
                lateralIn = away.magnitude() * Math.signum(away.dot(follower.closestNormal()));
                leg.maxLateralIn = Math.max(leg.maxLateralIn, Math.abs(lateralIn));
                double headingErrorRad = Angle.normalizeSigned(closest.heading() - pose.heading());
                // * 只記第一次：之後在終點前煞車的小晃動跟選項無關，算進來反而比不出差別
                if (leg.recoverSec < 0.0 && Math.abs(lateralIn) < kOnPathIn && Math.abs(headingErrorRad) < kOnPathRad) {
                    leg.recoverSec = tSec - legStartSec;
                }
                if (Math.abs(lateralIn) > kLostInches) return "離路線太遠，已停車：檢查里程計方向";
            }
            if (watched != null) watched.watchOvershoot(pose);   // * 到點後的休息時間也要看，衝過頭常常在那時發生
            if (tSec - lastRowSec >= kRowSec) {
                lastRowSec = tSec;
                addRow(tSec, watched == null ? 0 : leg != null ? done.size() + 1 : done.size(), pose.x(), pose.y(),
                        degrees(pose.heading()), lateralIn,
                        Math.hypot(follower.velocity().vx, follower.velocity().vy),
                        watched == null ? 0.0 : pose.distance(watched.path.endPose()));
            }

            // 3-4 這一趟結束
            boolean timedOut = leg != null && tSec - legStartSec > limitSec(leg.path);
            if (leg != null && (!busy || timedOut)) {
                leg.finish(!timedOut, tSec - legStartSec, pose);
                done.add(leg);
                leg = null;
                restStartSec = tSec;
            }
            return null;
        }

        @Override
        boolean isDone() {
            return done.size() >= legs && follower.velocity().linSpeed() < 0.5;
        }

        @Override
        String gainsJson() {
            return pedroGainsJson(translationP, headingP);
        }

        @Override
        String launchJson() {
            return ",\"pathIn\":" + pathJson();
        }

        @Override
        String extraJson() {
            StringBuilder sb = new StringBuilder(",\"pathIn\":").append(pathJson()).append(",\"legs\":[");
            for (int i = 0; i < done.size(); i++) sb.append(i == 0 ? "" : ",").append(done.get(i).toJson());
            return sb.append(']').toString();
        }

        /** 去程的路線點，給網頁先畫出來 */
        private String pathJson() {
            StringBuilder sb = new StringBuilder("[");
            int steps = isCurve ? 24 : 1;
            for (int i = 0; i <= steps; i++) {
                Vector2D p = paths[0].curve.get((double) i / steps);
                sb.append(i == 0 ? "" : ",").append(String.format(Locale.US, "[%.2f,%.2f]", p.x(), p.y()));
            }
            return sb.append(']').toString();
        }

        /** 一趟的統計 */
        private static final class Leg {
            final Path path;
            private boolean arrived;                 // false = 時間到了還沒到點
            private double timeSec, finalIn, finalDeg;
            private double maxLateralIn = 0.0;       // 離路線最遠多少
            private double overshootIn = 0.0;        // 沿終點方向衝過頭多少
            private double recoverSec = -1.0;        // 出發後多久第一次回到路線上；-1 = 還沒

            Leg(Path path) {
                this.path = path;
            }

            void watchOvershoot(Pose pose) {
                overshootIn = Math.max(overshootIn, pose.toVector2D().minus(path.endPose().toVector2D())
                        .dot(path.curve.tangent(1.0)));
            }

            void finish(boolean arrived, double timeSec, Pose pose) {
                this.arrived = arrived;
                this.timeSec = timeSec;
                if (recoverSec < 0.0) recoverSec = timeSec;   // 整趟都沒回到路線上
                finalIn = pose.distance(path.endPose());
                finalDeg = degrees(path.endPose().heading() - pose.heading());
            }

            String toJson() {
                return String.format(Locale.US, "{\"arrived\":%b,\"timeSec\":%.2f,\"finalIn\":%.2f,\"finalDeg\":%.2f,"
                                + "\"maxLateralIn\":%.2f,\"overshootIn\":%.2f,\"recoverSec\":%.2f}",
                        arrived, timeSec, finalIn, finalDeg, maxLateralIn, overshootIn, recoverSec);
            }
        }
    }

    // =====================================================================
    // 4. Dash：全速衝，再放掉油門滑行（跟 Pedro 官方的 Foresight 調參同一套量法）
    // =====================================================================

    /** {"distanceIn":48, "reverse":false}；reverse = 倒著衝，接在往前的後面，車子就會自己回到起點 */
    static final class Dash extends TunerTest {
        // 4-1 鎖死的小參數（不調）
        private static final double kCoastStartInPerSec = 30.0;  // 先煞到這麼慢才開始量滑行，避免滑太遠
        private static final double kCoastEndInPerSec = 2.0;     // 慢到這樣就算停
        private static final double kMaxSec = 8.0;               // 單位 s：超過就放棄

        private final double distanceIn;
        private final double direction;                          // +1 = 往前、-1 = 倒著
        private Localizer localizer;
        private Drivetrain drivetrain;
        private int phase = 0;                                   // 0 = 全速、1 = 煞車、2 = 滑行、3 = 結束
        private double maxSpeed = 0.0;                           // 單位 in/s：低通後的車速
        private double coastSpeed, coastStartIn, decel = 0.0;

        Dash(SwerveTuner host, JSONObject json) {
            super(host, "pedroDash", true, json, "tSec,phase,speedInPerSec,xIn");
            distanceIn = readRange(json, "distanceIn", 36.0, 60.0, 48.0);
            direction = json.optBoolean("reverse", false) ? -1.0 : 1.0;
            totalSec = kMaxSec;
        }

        @Override
        void begin() {
            localizer = new SubsystemLocalizer(host.swerve);
            drivetrain = createDrivetrain(host);
        }

        @Override
        String step(double tSec) {
            Pose pose = localizer.pose();
            double speed = direction * localizer.twist().toVector2D().x();   // 往要去的方向的速度 (in/s)
            double goneIn = direction * pose.x();
            if (goneIn < -3.0) return "車子走的方向反了：檢查驅動馬達方向與里程計方向";
            if (Math.abs(pose.y()) > 18.0) return "車子往旁邊走：檢查輪子零點與里程計方向";
            if (tSec > 1.5 && goneIn < 6.0) return "車子沒有前進：檢查驅動馬達與里程計";

            if (phase == 0) {
                // * 歪掉時轉回來；最高速取最後幾圈的平均（低通）
                drivetrain.drive(new DrivePowers(direction, 0, holdStraight(localizer)), false);
                maxSpeed += 0.2 * (speed - maxSpeed);
                if (goneIn >= distanceIn) phase = 1;
            } else if (phase == 1) {
                drivetrain.stop(true);
                if (speed < kCoastStartInPerSec) {
                    phase = 2;
                    coastSpeed = speed;
                    coastStartIn = goneIn;
                }
            } else {
                drivetrain.stop(false);
                if (speed < kCoastEndInPerSec) {
                    // 減速度 = (v0² − v1²) / (2 × 距離)
                    double coastIn = goneIn - coastStartIn;
                    if (coastIn < 0.5) return "沒有量到滑行：檢查里程計的速度";
                    decel = (coastSpeed * coastSpeed - speed * speed) / (2.0 * coastIn);
                    phase = 3;
                }
            }
            addRow(tSec, phase, speed, goneIn);
            return null;
        }

        @Override
        boolean isDone() {
            return phase == 3;
        }

        @Override
        String extraJson() {
            return String.format(Locale.US, ",\"maxSpeedInPerSec\":%.1f,\"coastDecelInPerSec2\":%.1f", maxSpeed, decel);
        }
    }

    // =====================================================================
    // 5. Brake：幾種速度各煞一次，量煞車要多遠（跟 Pedro 官方的 Forward / Heading Braking 同一套量法）
    // =====================================================================

    /** {}：先前後來回跑 6 趟，再左右轉 6 次；網頁用「速度、距離」算出 PedroConstants 3-1-0 的煞車數字 */
    static final class Brake extends TunerTest {
        // 5-1 鎖死的小參數（不調）
        private static final double[] kDrivePowers = {0.7, 0.7, 0.5, 0.5, 0.35, 0.35};   // 一正一反，車子會自己回來
        private static final double[] kTurnPowers = {0.6, 0.6, 0.4, 0.4, 0.25, 0.25};
        private static final double kDriveIn = 30.0;             // 單位 in：每一趟跑多遠才煞車
        private static final double kTurnSec = 1.2;              // 單位 s：每次轉多久才煞車
        private static final double kRestSec = 0.35;             // 單位 s：停住之後再等多久
        private static final double kStillInPerSec = 2.0;        // 單位 in/s：比這慢就算停住（里程計的速度本來就會跳一點）
        private static final double kStillRadPerSec = 0.1;       // 單位 rad/s
        private static final double kStuckSec = 4.0;             // 單位 s：一趟最多這麼久

        private Localizer localizer;
        private Drivetrain drivetrain;
        private int trial = 0;
        private boolean braking = false, facing = false;         // facing = 車頭已經轉回來
        private double phaseStartSec = 0.0, stillSec = 0.0, lastSec = 0.0;
        private double turnedRad = 0.0, lastHeadingRad = 0.0;    // 連續角度：轉超過半圈也不會跳
        private Pose from;                                       // 這一趟從哪裡開始
        private double brakeSpeed, brakeTurnedRad;               // 開始煞車那一刻
        private Pose brakePose;
        private final StringBuilder drives = new StringBuilder(), turns = new StringBuilder();

        Brake(SwerveTuner host, JSONObject json) {
            super(host, "pedroBrake", true, json, "tSec,trial,braking,speedInPerSec,turnRadPerSec");
            totalSec = 45.0;
        }

        @Override
        void begin() {
            localizer = new SubsystemLocalizer(host.swerve);
            drivetrain = createDrivetrain(host);
            from = localizer.pose();
        }

        @Override
        String step(double tSec) {
            Pose pose = localizer.pose();
            boolean turning = trial >= kDrivePowers.length;
            double direction = trial % 2 == 0 ? 1.0 : -1.0;
            double speed = direction * localizer.twist().toVector2D().x(), omega = direction * localizer.velocity().omega;
            turnedRad += Angle.normalizeSigned(pose.heading() - lastHeadingRad);
            lastHeadingRad = pose.heading();
            double phaseSec = tSec - phaseStartSec;
            if (trial == kDrivePowers.length + kTurnPowers.length) {
                // 5-4 都量完了：車頭轉回一開始的方向，下一步的「前面」才不會跑掉
                drivetrain.drive(new DrivePowers(0, 0, holdStraight(localizer)), false);
                facing = phaseSec > 2.0 || Math.abs(pose.heading()) < Math.toRadians(4.0) && Math.abs(omega) < 0.3;
                addRow(tSec, trial, 1, speed, omega);
                return null;
            }
            if (pose.x() < -24.0 || pose.x() > kDriveIn + 36.0 || Math.abs(pose.y()) > 24.0) return "車子跑太遠：檢查輪子零點與里程計方向";
            if (phaseSec > kStuckSec) return braking ? "車子一直停不下來：檢查里程計的速度" : "車子沒有動：檢查驅動馬達與里程計";

            if (!braking) {
                // 5-2 加速
                double power = direction * (turning ? kTurnPowers[trial - kDrivePowers.length] : kDrivePowers[trial]);
                drivetrain.drive(turning ? new DrivePowers(0, 0, power) : new DrivePowers(power, 0, holdStraight(localizer)), false);
                if (turning ? phaseSec >= kTurnSec : direction * (pose.x() - from.x()) >= kDriveIn) {
                    braking = true;
                    phaseStartSec = tSec;
                    stillSec = 0.0;
                    brakeSpeed = turning ? omega : speed;
                    brakePose = pose;
                    brakeTurnedRad = turnedRad;
                }
            } else {
                // 5-3 煞車，停穩之後記一筆 [速度, 距離]
                drivetrain.stop(true);
                stillSec = Math.abs(speed) < kStillInPerSec && Math.abs(omega) < kStillRadPerSec ? stillSec + tSec - lastSec : 0.0;
                if (stillSec >= kRestSec) {
                    StringBuilder out = turning ? turns : drives;
                    out.append(out.length() == 0 ? "" : ",").append(String.format(Locale.US, "[%.3f,%.3f]", brakeSpeed,
                            turning ? direction * (turnedRad - brakeTurnedRad) : direction * (pose.x() - brakePose.x())));
                    trial++;
                    braking = false;
                    phaseStartSec = tSec;
                    from = pose;
                }
            }
            lastSec = tSec;
            addRow(tSec, trial, braking ? 1 : 0, speed, omega);
            return null;
        }

        @Override
        boolean isDone() {
            return facing;
        }

        @Override
        String extraJson() {
            return ",\"drives\":[" + drives + "],\"turns\":[" + turns + "]";
        }
    }
}
