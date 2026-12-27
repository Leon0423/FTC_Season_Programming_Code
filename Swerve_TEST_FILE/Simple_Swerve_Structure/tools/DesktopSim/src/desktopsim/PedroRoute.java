package desktopsim;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.paths.interpolator.PiecewiseInterpolator;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Swerve.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Swerve.Constants.GyroConstants;
import org.firstinspires.ftc.teamcode.Swerve.core.SwerveModule;
import org.firstinspires.ftc.teamcode.Swerve.pedro.PedroConstants;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Function;
import java.util.function.LongSupplier;

/**
 * 「自動路徑」網頁選 Pedro 時用的：畫的路線 → 真的 Pedro 路徑、Java 寫法，並用車上同一份 PedroConstants 跑一次
 *
 * * 單位跟 Pedro 一樣是 in / rad；網頁送來的角度是 deg，只在 readPieces() 換算
 * ! Pedro 的設定是整個程式共用的 static，所以只能透過 withParams() 暫時換掉，用完一定還原
 *
 * 檔案分區：
 *   1. Params：網頁可以調的 9 個值
 *   2. 欄位與建構子
 *   3. 文字 → 路徑
 *   4. 跑一次（流程跟 Swerve_Autonomous 一樣）
 *   5. 工具方法
 *   6. 內部類別：Step、Piece、Shape、Run、SimLocalizer
 */
final class PedroRoute {

    // =====================================================================
    // 1. Params：網頁可以調的 9 個值，一開始是 PedroConstants 3-1 的數字
    // =====================================================================

    static final class Params {
        double maxSpeedInPerSec = PedroConstants.kMaxSpeedInPerSec;
        double naturalDecelInPerSec2 = PedroConstants.kNaturalDecelInPerSec2;
        double translationP = PedroConstants.kTranslationP;
        double headingP = PedroConstants.kHeadingP;
        double headingDriveRatio = PedroConstants.kHeadingDriveRatio;
        double translationalToleranceIn = PedroConstants.kTranslationalDeviationToleranceIn;
        double headingToleranceDeg = PedroConstants.kHeadingDeviationToleranceDeg;
        boolean brakeAtEnd = PedroConstants.kBrakeAtEnd;
        boolean cosineScale = PedroConstants.kCosineScale;
    }

    /** 暫時換成 params 的設定做 job，做完（或出錯）都還原成原本的 */
    static <T> T withParams(Params params, Function<Algorithm, T> job) {
        ForesightConfig config = PedroConstants.foresightConfig;
        PedroConstants.Gains gains = new PedroConstants.Gains();
        gains.translationP = params.translationP;
        gains.headingP = params.headingP;
        gains.maxSpeedInPerSec = params.maxSpeedInPerSec;
        gains.naturalDecelInPerSec2 = params.naturalDecelInPerSec2;
        // 1-1 地板比較滑時煞車也會比較慢：跟著自然減速度等比例換
        gains.brakeDecelInPerSec2 *= params.naturalDecelInPerSec2 / PedroConstants.kNaturalDecelInPerSec2;
        try {
            // ! 3-1-1 的選項會被 createAlgorithm() 設回常數，要在它後面改
            Algorithm algorithm = PedroConstants.createAlgorithm(gains);
            config.headingDriveRatio.set(params.headingDriveRatio);
            config.brakeAtEnd.set(params.brakeAtEnd);
            config.translationalDeviationTolerance.set(params.translationalToleranceIn);
            config.headingDeviationTolerance.set(Math.toRadians(params.headingToleranceDeg));
            config.cosineScale.set(params.cosineScale);
            return job.apply(algorithm);
        } finally {
            PedroConstants.createAlgorithm();   // 全部設回常數
        }
    }

    // =====================================================================
    // 2. 欄位與建構子
    // =====================================================================

    private static final double kMinSpanIn = 1.0;   // 一段的起點和終點至少要離這麼遠

    final Pose start;
    final List<Step> steps = new ArrayList<>();
    final List<List<double[]>> shapes = new ArrayList<>();   // 每一段的點
    final List<Double> headsDeg = new ArrayList<>();         // 每一段走完時的車頭

    /** ! 只能在 withParams() 裡面建立：限速的換算要讀 Pedro 的設定 */
    PedroRoute(String text) {
        List<Piece> pieces = readPieces(text);
        start = pieces.remove(0).end;

        // 2-1 一段一段做；不停車的跟下一段合成同一條 Path
        Vector2D from = start.toVector2D();
        double headingDeg = Math.toDegrees(start.heading());
        List<Path> joined = new ArrayList<>();
        List<String> codes = new ArrayList<>();
        List<double[]> points = new ArrayList<>();
        for (int i = 0; i < pieces.size(); i++) {
            Piece piece = pieces.get(i);
            String name = "第 " + (i + 1) + " 段：";
            // ! 曲線繞一圈回到起點也不行：Pedro 找「離車子最近的點」會直接找到終點，一出發就當成走完了
            if (from.distance(piece.end.toVector2D()) < kMinSpanIn) {
                throw new IllegalArgumentException(name + "起點和終點太近，Pedro 走不了；要繞一圈請拆成兩段");
            }
            Shape shape = shape(piece, from, headingDeg, name);
            List<double[]> mine = samplePoints(shape.path, piece.speedMps);
            headingDeg = Math.toDegrees(shape.path.heading(1.0));
            from = piece.end.toVector2D();
            joined.add(shape.path);
            codes.add(shape.code);
            points.addAll(mine);
            shapes.add(mine);
            headsDeg.add(headingDeg);

            boolean last = i == pieces.size() - 1;
            if (piece.passThrough && !last) {
                if (piece.hasAction) throw new IllegalArgumentException(name + "Pedro 不停車的段不能放到點動作，請關掉「不停車」或刪掉動作");
                continue;
            }
            steps.add(new Step(joined.size() == 1 ? joined.get(0) : Paths.path(joined.toArray(new Path[0])),
                    joined.size() == 1 ? codes.get(0) : "com.pedropathing.api.Paths.path(" + String.join(", ", codes) + ")",
                    i, piece.pauseSec, points));
            joined.clear();
            codes.clear();
            points = new ArrayList<>();
        }
    }

    // =====================================================================
    // 3. 文字 → 路徑
    // =====================================================================

    /** 格式見 SwerveDesktopSim.drawnRoute()；第一個是起點 */
    private static List<Piece> readPieces(String text) {
        List<Piece> pieces = new ArrayList<>();
        for (String line : text.trim().split("\\R")) {
            String[] words = line.trim().split(" ");
            double[] v = Arrays.stream(words).skip(1).mapToDouble(Double::parseDouble).toArray();
            Piece piece = pieces.isEmpty() ? null : pieces.get(pieces.size() - 1);
            switch (words[0]) {
                case "start":
                    pieces.add(new Piece("start", new double[0], new Pose(v[0], v[1], Math.toRadians(v[2]))));
                    break;
                case "line": case "curve": case "spline":
                    pieces.add(new Piece(words[0], Arrays.copyOf(v, v.length - 2), new Pose(v[v.length - 2], v[v.length - 1])));
                    break;
                case "arc": throw new IllegalArgumentException("Pedro 沒有圓弧：請把第 " + pieces.size() + " 段改成曲線");
                case "turn": throw new IllegalArgumentException("Pedro 不能原地轉：請刪掉第 " + pieces.size() + " 段，改在前後的路線上邊走邊轉");
                case "heading": case "headingAt": case "tangent": case "tangentReversed": case "facePoint":
                    piece.head = words[0];
                    piece.headValues = v;
                    break;
                case "speed": piece.speedMps = v[0]; break;
                case "passThrough": piece.passThrough = true; break;   // Pedro 沒有「經過速度」，數字略過
                case "then": piece.hasAction = true; piece.pauseSec = v[0]; break;
                default: throw new IllegalArgumentException("看不懂：" + line);
            }
        }
        return pieces;
    }

    /** 一段 → Path 與它的 Java 寫法；兩個寫在一起，改的時候才不會只改到一邊 */
    private static Shape shape(Piece piece, Vector2D from, double fromDeg, String name) {
        // 3-1 形狀
        List<Pose> poses = new ArrayList<>();
        poses.add(new Pose(from.x(), from.y()));
        for (int i = 0; i < piece.mids.length; i += 2) poses.add(new Pose(piece.mids[i], piece.mids[i + 1]));
        poses.add(piece.end);
        List<String> texts = new ArrayList<>();
        for (Pose pose : poses) texts.add(poseCode(pose.x(), pose.y()));
        Pose[] all = poses.toArray(new Pose[0]);
        Path path = piece.shape.equals("line") ? Paths.line(all[0], all[1])
                : piece.shape.equals("curve") ? Paths.curve(all) : Paths.through(all);
        String code = (piece.shape.equals("spline") ? "com.pedropathing.api.Paths.through" : piece.shape)
                + "(" + String.join(", ", texts) + ")";

        // 3-2 車頭
        double[] v = piece.headValues;
        switch (piece.head) {
            case "heading":
                path = path.linear(rad(fromDeg), rad(v[0]));
                code += ".linear(" + radCode(fromDeg) + ", " + radCode(v[0]) + ")";
                break;
            case "headingAt": {
                // * 規則跟自寫的 headingAt() 一樣：從上一段的角度開始，最後一個位置之後維持不變
                PiecewiseInterpolator pieces = Interpolator.piecewise();
                String kInterpolator = "com.pedropathing.paths.interpolator.Interpolator";
                code += ".heading(" + kInterpolator + ".piecewise()";
                double at = 0.0, deg = fromDeg;
                for (int i = 0; i < v.length; i += 2) {
                    if (v[i] == 0.0 && i == 0) {   // 0 成就指定角度 = 一開始就要是這個角度
                        deg = v[1];
                        continue;
                    }
                    if (v[i] <= at || v[i] > 1.0) throw new IllegalArgumentException(name + "「幾成」要由小到大，而且在 0 ~ 1 之間");
                    pieces = pieces.until(v[i], Interpolator.linear(rad(deg), rad(v[i + 1])));
                    code += ".until(" + number(v[i]) + ", " + kInterpolator + ".linear(" + radCode(deg) + ", " + radCode(v[i + 1]) + "))";
                    at = v[i];
                    deg = v[i + 1];
                }
                if (at < 1.0) {
                    pieces = pieces.until(1.0, Interpolator.constant(rad(deg)));
                    code += ".until(1, " + kInterpolator + ".constant(" + radCode(deg) + "))";
                }
                path = path.heading(pieces);
                code += ")";
                break;
            }
            case "tangent":
                path = path.tangent();
                code += ".tangent()";
                break;
            case "tangentReversed":
                path = path.reverseTangent();
                code += ".reverseTangent()";
                break;
            case "facePoint":
                path = path.facingPoint(new Pose(v[0], v[1]));
                code += ".facingPoint(" + poseCode(v[0], v[1]) + ")";
                break;
            default:
                path = path.constant(rad(fromDeg));
                code += ".constant(" + radCode(fromDeg) + ")";
        }

        // 3-3 限速
        double ratio = speedRatio(piece.speedMps);
        if (ratio < 1.0) {
            path = path.with(PedroConstants.foresightConfig.maxPathSpeed.at(ratio));
            code += ".with(PedroConstants.foresightConfig.maxPathSpeed.at(" + number(ratio) + "))";
        }
        return new Shape(path, code);
    }

    /**
     * 想要的車速 (m/s) → Pedro 的 maxPathSpeed；1 = 沒有限速（有填車速時最多 0.99，限速才不會不見）
     * * 不是直接相除：Pedro 前進功率的 kV 故意設得比實際需要的大，填 0.4 大約就有最高速的 6 成
     */
    private static double speedRatio(double mps) {
        if (Double.isInfinite(mps)) return 1.0;
        double power10 = PedroConstants.foresightConfig.coast.get().calculate(10, 10);
        double power20 = PedroConstants.foresightConfig.coast.get().calculate(20, 20);
        double kV = (power20 - power10) / 10, kS = 2 * power10 - power20;
        double ratio = mps / DriveConstants.kMaxAchievableSpeedMps * (1 - kS)
                / (kV * PedroConstants.foresightConfig.maxAchievableForwardVelocity.get());
        return SwerveDesktopSim.clamp(Math.round(ratio * 100) / 100.0, 0.01, 0.99);
    }

    /** 大約每 1 in 一點：x、y (in)、車頭 (deg)、速度上限 (m/s) */
    private static List<double[]> samplePoints(Path path, double speedMps) {
        int count = Math.max(1, (int) Math.ceil(path.curve.length()));
        List<double[]> points = new ArrayList<>();
        for (int i = 0; i <= count; i++) {
            double t = path.curve.parameter((double) i / count);
            Vector2D at = path.curve.get(t);
            points.add(new double[]{at.x(), at.y(), Math.toDegrees(path.heading(t)),
                    Math.min(speedMps, DriveConstants.kMaxAchievableSpeedMps)});
        }
        return points;
    }

    // =====================================================================
    // 4. 跑一次（流程跟 Swerve_Autonomous 一樣）
    // =====================================================================

    /** 另外拿一台車跑完，不會動到畫面上那台；車子的位置、誤差都是物理裡真正的位置 */
    Run drive(Algorithm algorithm, double loopSec, int loopsPerPoint, double maxSec) {
        LongSupplier clock = SwerveModule.nanoClock;
        try {
            // 4-1 放在起點：假 Pinpoint 一開始回報的就是真正的位置，跟起點一致
            RobotPhysics physics = new RobotPhysics();   // 沒有牆：會超出場地時，網頁已經用紅色標出來
            physics.place(DistanceUnit.INCH.toMeters(start.x()), DistanceUnit.INCH.toMeters(start.y()), start.heading());
            SimHardware hardware = new SimHardware(physics, 1);
            hardware.resync();
            Follower follower = new Follower(new SimLocalizer(hardware), PedroConstants.createDrivetrain(hardware), algorithm);
            for (int i = 0; i < 5; i++) {   // 先靜止幾圈，讓感測器讀到位置
                follower.update(loopSec);
                hardware.advance(loopSec);
            }
            follower.setPose(start);

            // 4-2 走路徑 → 停留 → 下一段；逾時就停車、跳下一段
            Run run = new Run();
            int index = 0;
            double stateSec = 0.0, sec = 0.0, holdSec = 0.0, t = 0.0;
            boolean pausing = false;
            follower.follow(steps.get(0).path);
            for (int loop = 0; ; loop++) {
                Vector2D at = Vector2D.cartesian(DistanceUnit.METER.toInches(physics.x), DistanceUnit.METER.toInches(physics.y));
                boolean last = index >= steps.size() || sec > maxSec;
                if (last || loop % loopsPerPoint == 0) {
                    run.points.add(new double[]{at.x(), at.y(), Math.toDegrees(physics.headingRad), Math.hypot(physics.vx, physics.vy)});
                }
                if (last) {
                    run.finished = index >= steps.size();
                    return run;
                }
                follower.update(loopSec);
                Step step = steps.get(index);
                if (!pausing) {
                    // 離路線多遠；最後 0.1% 是在終點附近修正，不算
                    t = step.path.curve.closestParameter(at, t);
                    if (t < 0.999) run.lateralCm = Math.max(run.lateralCm, toCm(at.distance(step.path.curve.get(t))));
                    // ! 「在終點附近太久就算到點」Pedro 是用真實時間算的，這裡一眨眼就跑完好幾秒，所以改用模擬時間自己算
                    holdSec = follower.holding() ? holdSec + loopSec : 0.0;
                    boolean arrived = !follower.isBusy()
                            || holdSec * 1000 > PedroConstants.foresightConfig.timeoutConstraint.get();
                    if (arrived || stateSec > 2.0 + step.path.curve.length() / 10.0) {   // 逾時的算法跟 Swerve_Autonomous 的 Step 一樣
                        if (!arrived) {
                            run.timeouts++;
                            follower.stop();
                            follower.drivetrain.stop();
                        }
                        Pose end = step.path.endPose();
                        run.errorCm = Math.max(run.errorCm, toCm(at.distance(end.toVector2D())));
                        run.errorDeg = Math.max(run.errorDeg, Math.abs(Math.toDegrees(
                                Math.IEEEremainder(physics.headingRad - step.path.heading(1.0), 2 * Math.PI))));
                        pausing = true;
                        stateSec = 0.0;
                    }
                }
                if (pausing && stateSec >= step.pauseSec) {
                    index++;
                    if (index < steps.size()) follower.follow(steps.get(index).path);
                    pausing = false;
                    stateSec = holdSec = t = 0.0;
                }
                hardware.advance(loopSec);
                sec += loopSec;
                stateSec += loopSec;
            }
        } finally {
            SwerveModule.nanoClock = clock;
        }
    }

    // =====================================================================
    // 5. 工具方法
    // =====================================================================

    /** 維持上一段的角度時會有很長的小數，留 1 位就好；路徑與程式碼用同一個值 */
    private static double tidyDeg(double deg) {
        return Math.round(deg * 10) / 10.0;
    }

    private static double rad(double deg) {
        return Math.toRadians(tidyDeg(deg));
    }

    private static String radCode(double deg) {
        return "Math.toRadians(" + number(tidyDeg(deg)) + ")";
    }

    private static String poseCode(double xInches, double yInches) {
        return "new Pose(" + number(xInches) + ", " + number(yInches) + ")";
    }

    private static String number(double value) {
        return SwerveDesktopSim.number(value);
    }

    private static double toCm(double inches) {
        return DistanceUnit.INCH.toCm(inches);
    }

    // =====================================================================
    // 6. 內部類別
    // =====================================================================

    /** Swerve_Autonomous 的一個 addStep()；lastPiece = 畫的第幾段（從 0 開始），動作寫在那一段 */
    static final class Step {
        final Path path;
        final String code;
        final int lastPiece;
        final double pauseSec;
        final List<double[]> points;

        Step(Path path, String code, int lastPiece, double pauseSec, List<double[]> points) {
            this.path = path;
            this.code = code;
            this.lastPiece = lastPiece;
            this.pauseSec = pauseSec;
            this.points = points;
        }
    }

    /** 畫的一段；mids = 中間點 x、y 交替 */
    private static final class Piece {
        final String shape;
        final double[] mids;
        final Pose end;
        String head = "keep";
        double[] headValues = {};
        double speedMps = Double.POSITIVE_INFINITY, pauseSec = 0.0;
        boolean passThrough = false, hasAction = false;

        Piece(String shape, double[] mids, Pose end) {
            this.shape = shape;
            this.mids = mids;
            this.end = end;
        }
    }

    private static final class Shape {
        final Path path;
        final String code;

        Shape(Path path, String code) {
            this.path = path;
            this.code = code;
        }
    }

    /**
     * 讀假 Pinpoint 的定位器，換算跟 Pedro 的 PinpointLocalizer 一樣
     * * 不用 PedroConstants.createLocalizer()：它建立時會真的停 0.5 s 等 IMU 校正，每拉一次滑桿模擬器就會卡一下
     */
    private static final class SimLocalizer implements Localizer {
        private final GoBildaPinpointDriver pinpoint;
        private MotionState state;

        SimLocalizer(SimHardware hardware) {
            pinpoint = hardware.get(GoBildaPinpointDriver.class, GyroConstants.kPinpointName);
            update();
        }

        @Override
        public void update() {
            pinpoint.update();
            state = MotionState.ofVelocity(
                    new Pose(pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH), pinpoint.getHeading(AngleUnit.RADIANS)),
                    new Velocity(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH),
                            pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS)));
        }

        @Override
        public MotionState state() {
            return state;
        }

        @Override
        public void setPose(Pose pose) {
            pinpoint.setPosX(pose.x(), DistanceUnit.INCH);
            pinpoint.setPosY(pose.y(), DistanceUnit.INCH);
            pinpoint.setHeading(pose.heading(), AngleUnit.RADIANS);
            state = state.withPose(pose);
        }

        @Override
        public void reset() {
        }
    }

    /** 跑一次的結果；誤差都取最差的那一段 */
    static final class Run {
        final List<double[]> points = new ArrayList<>();   // x、y (in)、車頭 (deg)、車速 (m/s)
        double lateralCm, errorCm, errorDeg;
        int timeouts;
        boolean finished;
    }
}
