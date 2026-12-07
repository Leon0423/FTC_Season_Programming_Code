package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.SwerveTuning;
import org.firstinspires.ftc.teamcode.swerve.dashboard.SwerveDashboardTelemetry;
import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwervePod;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.PidfGains;
import org.firstinspires.ftc.teamcode.swerve.swerveutil.SwerveMath;

/**
 * System identification for the swerve turning loop.
 *
 * <p>Test signal: P is set high and the output limit low, so the existing
 * turning PID saturates at +/-TEST_MAX_OUTPUT_PERCENT for most of each phase. The
 * servo power is then close to an open-loop step, which decouples power from
 * angular velocity.</p>
 *
 * <p>Model (discrete ARX, power applied over interval k-1-d .. k-d):</p>
 * <pre>
 *     v[k] = alpha * v[k-1] + beta * u[k-1-d] + gamma
 *     tau  = -dt / ln(alpha)
 *     K    = beta / (1 - alpha)          [rad/s per unit power]
 * </pre>
 *
 * <p>Gains (SimplePidController: u = P*e + D*de/dt, e in rad):</p>
 * <pre>
 *     P = tau * wn^2 / K
 *     D = (2 * zeta * wn * tau - 1) / K
 * </pre>
 *
 * Controls: A start, B abort, LB/RB module, D-pad up/down wn.
 */
@TeleOp(name = "_7_Swerve AutoTune PID", group = "Swerve Diagnostics")
public class _7_SwerveAutoTunePID extends LinearOpMode {
    private enum Selection {
        FL("FL"), FR("FR"), BL("BL"), BR("BR");

        final String label;

        Selection(String label) {
            this.label = label;
        }
    }

    // ===== Test signal =====
    private static final double TEST_P = 8.0;              // power per rad, saturates beyond ~2 deg
    private static final double TEST_MAX_OUTPUT_PERCENT = 30.0;
    private static final double TEST_STEP_DEGREES = 60.0;
    private static final double TEST_PHASE_SECONDS = 0.8;
    private static final double TEST_TOTAL_SECONDS = 8.0;

    // ===== Identification limits =====
    private static final int MAX_SAMPLES = 4000;
    private static final int MAX_DELAY_SAMPLES = 3;
    private static final int MIN_EQUATIONS = 100;
    private static final double MIN_DT = 0.002;
    private static final double MAX_DT = 0.080;
    private static final double MIN_R2 = 0.5;
    private static final double MIN_PEAK_VELOCITY = 0.5;   // rad/s
    private static final double MAX_TAU = 1.0;

    // ===== Gain design =====
    private static final double DESIRED_DAMPING = 0.70;
    private static final double WN_MIN = 2.0;
    private static final double WN_MAX = 30.0;
    private static final double WN_STEP = 1.0;
    private static final double WN_DELAY_FACTOR = 0.3;     // wn <= factor / dead time

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime testTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();

    private final double[] time = new double[MAX_SAMPLES];
    private final double[] angle = new double[MAX_SAMPLES];  // unwrapped, rad
    private final double[] power = new double[MAX_SAMPLES];
    private int sampleCount;

    private Selection selection = Selection.FL;
    private boolean running;
    private double requestedWn = 10.0;
    private double centerAngleRad;
    private double targetAngleRad;
    private double previousAngleRad;
    private double unwrappedAngleRad;
    private int phase;
    private Model lastModel;
    private String lastMessage = "";

    // * 只暫時覆蓋「被測那顆 pod」的 PIDF，其他三顆不受影響。
    private SwervePod savedPod;
    private PidfGains savedTurnGains;
    private double savedTurnMaxOutput;
    private double savedTurnDeadbandDeg;
    private boolean tuningSaved;

    @Override
    public void runOpMode() {
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap, false);
        SwerveDashboardTelemetry dashboard = new SwerveDashboardTelemetry();

        telemetry.addLine("Swerve turning AutoTune");
        telemetry.addLine("Robot must be lifted; drive motors remain at zero.");
        telemetry.addLine("A: start   B: abort   LB/RB: module   DPad up/down: wn");
        telemetry.update();
        waitForStart();

        swerve.periodic();
        loopTimer.reset();

        try {
            while (opModeIsActive()) {
                double loopMs = loopTimer.milliseconds();
                loopTimer.reset();

                handleButtons(swerve);
                swerve.periodic();
                stopUnselected(swerve);

                if (running) {
                    updateTest(swerve);
                } else {
                    selectedModule(swerve).stop();
                }
                swerve.stopDriveMotorsOnly();

                addTelemetry(swerve, loopMs);
                dashboard.send(telemetry, swerve, loopMs, 0.0, 0.0, 0.0);
                telemetry.update();
                idle();
            }
        } finally {
            restoreTuning();
            swerve.stopModules();
        }
    }

    // ===== Input =====

    private void handleButtons(SwerveSubsystem swerve) {
        if (gamepad1.dpadUpWasPressed()) {
            requestedWn = Math.min(WN_MAX, requestedWn + WN_STEP);
        }
        if (gamepad1.dpadDownWasPressed()) {
            requestedWn = Math.max(WN_MIN, requestedWn - WN_STEP);
        }

        if (!running) {
            if (gamepad1.leftBumperWasPressed()) {
                selection = previousSelection(selection);
                clearResult();
            }
            if (gamepad1.rightBumperWasPressed()) {
                selection = nextSelection(selection);
                clearResult();
            }
            if (gamepad1.aWasPressed()) {
                startTest(swerve);
            }
        } else if (gamepad1.bWasPressed()) {
            abortTest(swerve, "Test aborted");
        }
    }

    private void clearResult() {
        lastModel = null;
        lastMessage = "";
    }

    // ===== Test lifecycle =====

    private void startTest(SwerveSubsystem swerve) {
        SwerveModule module = selectedModule(swerve);
        if (!module.isSafeToCommand()) {
            lastModel = null;
            lastMessage = "Encoder is not in a safe state";
            return;
        }

        SwervePod pod = module.getPod();
        saveTuning(pod);
        // F 維持原值（和改版前一樣不動靜摩擦前饋），只把 P 拉高、I/D 歸零。
        SwerveTuning.setTurnGains(pod, new PidfGains(TEST_P, 0.0, 0.0, savedTurnGains.f));
        SwerveTuning.turnDeadbandDeg = 0.0;
        SwerveTuning.turnMaxOutputPercent = TEST_MAX_OUTPUT_PERCENT;

        centerAngleRad = module.getCurrentAngleRad();
        targetAngleRad = centerAngleRad + Math.toRadians(TEST_STEP_DEGREES);
        previousAngleRad = centerAngleRad;
        unwrappedAngleRad = 0.0;
        phase = 0;
        sampleCount = 0;
        clearResult();
        testTimer.reset();
        phaseTimer.reset();
        running = true;
    }

    private void updateTest(SwerveSubsystem swerve) {
        SwerveModule module = selectedModule(swerve);

        if (!module.isSafeToCommand()) {
            abortTest(swerve, "Encoder fault during test");
            return;
        }
        double elapsed = testTimer.seconds();
        if (elapsed >= TEST_TOTAL_SECONDS || sampleCount >= MAX_SAMPLES) {
            finishTest(swerve);
            return;
        }

        if (phaseTimer.seconds() >= TEST_PHASE_SECONDS) {
            phase++;
            phaseTimer.reset();
            targetAngleRad = ((phase & 1) == 0)
                    ? centerAngleRad + Math.toRadians(TEST_STEP_DEGREES)
                    : centerAngleRad - Math.toRadians(TEST_STEP_DEGREES);
        }

        // Angle used by the PID this loop is the cached value from periodic(),
        // so angle[k] and power[k] belong to the same loop. power[k] acts on
        // the interval k -> k+1.
        module.alignTurningOnly(targetAngleRad, false);
        recordSample(module, elapsed);
    }

    private void recordSample(SwerveModule module, double elapsedSeconds) {
        double currentAngle = module.getCurrentAngleRad();
        double output = module.getTurningOutput();
        if (!Double.isFinite(currentAngle) || !Double.isFinite(output)) {
            return;
        }
        unwrappedAngleRad += SwerveMath.angleDifferenceRad(currentAngle, previousAngleRad);
        previousAngleRad = currentAngle;

        time[sampleCount] = elapsedSeconds;
        angle[sampleCount] = unwrappedAngleRad;
        power[sampleCount] = output;
        sampleCount++;
    }

    private void finishTest(SwerveSubsystem swerve) {
        selectedModule(swerve).stop();
        restoreTuning();
        running = false;
        identifyModel();
        reportResult();
    }

    /** 把結果寫進 DS 底部的 log 與 logcat，避免畫面刷新後看不到。 */
    private void reportResult() {
        String summary;
        if (lastModel != null) {
            Design design = design(lastModel, requestedWn);
            summary = String.format(java.util.Locale.US,
                    "%s TurnP=%.5f TurnD=%.5f (K=%.3f tau=%.4f R2=%.3f wn=%.1f)",
                    selection.label, design.p, design.d, lastModel.k, lastModel.tau,
                    lastModel.rSquared, design.wnUsed);
        } else {
            summary = selection.label + " AutoTune failed: " + lastMessage
                    + " (samples=" + sampleCount + ")";
        }
        telemetry.log().add(summary);
        RobotLog.ii("SwerveAutoTune", summary);
    }

    private void abortTest(SwerveSubsystem swerve, String message) {
        selectedModule(swerve).stop();
        restoreTuning();
        running = false;
        sampleCount = 0;
        lastModel = null;
        lastMessage = message;
    }

    private void saveTuning(SwervePod pod) {
        if (tuningSaved) {
            return;
        }
        savedPod = pod;
        savedTurnGains = SwerveTuning.getTurnGains(pod);
        savedTurnMaxOutput = SwerveTuning.turnMaxOutputPercent;
        savedTurnDeadbandDeg = SwerveTuning.turnDeadbandDeg;
        tuningSaved = true;
    }

    private void restoreTuning() {
        if (!tuningSaved) {
            return;
        }
        SwerveTuning.setTurnGains(savedPod, savedTurnGains);
        SwerveTuning.turnMaxOutputPercent = savedTurnMaxOutput;
        SwerveTuning.turnDeadbandDeg = savedTurnDeadbandDeg;
        tuningSaved = false;
    }

    // ===== Identification =====

    private void identifyModel() {
        lastModel = null;
        if (sampleCount < MIN_EQUATIONS + MAX_DELAY_SAMPLES + 2) {
            lastMessage = "Too few valid samples";
            return;
        }

        double[] vel = new double[sampleCount];
        boolean[] velOk = new boolean[sampleCount];
        double peakVelocity = 0.0;
        for (int k = 1; k < sampleCount; k++) {
            double dt = time[k] - time[k - 1];
            if (dt >= MIN_DT && dt <= MAX_DT) {
                vel[k] = (angle[k] - angle[k - 1]) / dt;
                velOk[k] = Double.isFinite(vel[k]);
                if (velOk[k]) {
                    peakVelocity = Math.max(peakVelocity, Math.abs(vel[k]));
                }
            }
        }
        if (peakVelocity < MIN_PEAK_VELOCITY) {
            lastMessage = "Wheel barely moved; check servo power/direction";
            return;
        }

        Fit best = null;
        for (int delay = 0; delay <= MAX_DELAY_SAMPLES; delay++) {
            Fit fit = fitArx(vel, velOk, delay);
            if (fit != null && (best == null || fit.rSquared > best.rSquared)) {
                best = fit;
            }
        }
        if (best == null) {
            lastMessage = "Regression failed; too few clean samples or singular";
            return;
        }

        // alpha = exp(-dt/tau)。servo 反應(tau 幾 ms)遠快於 loop(~20 ms)時，
        // alpha 會趨近 0 甚至因雜訊變負，tau 無法辨識。這時改用純積分模型
        // v[k] = K*u[k-1-d] + c（tau 視為 0），K 一樣可以準確量到。
        boolean tooFastForLoop = best.alpha < 1.0 && best.alpha < Math.exp(-2.0);
        if (tooFastForLoop) {
            Fit fast = null;
            for (int delay = 0; delay <= MAX_DELAY_SAMPLES; delay++) {
                Fit fit = fitIntegrator(vel, velOk, delay);
                if (fit != null && (fast == null || fit.rSquared > fast.rSquared)) {
                    fast = fit;
                }
            }
            if (fast == null) {
                lastMessage = "Regression failed (integrator model)";
                return;
            }
            if (!(fast.beta > 0.0) || !Double.isFinite(fast.beta)) {
                lastMessage = "K <= 0 (K=" + format(fast.beta) + "); check servo/encoder direction";
                return;
            }
            if (fast.rSquared < MIN_R2) {
                lastMessage = "Fit quality too low (R2=" + format(fast.rSquared) + ")";
                return;
            }
            lastModel = new Model(0.0, fast.beta, fast.rSquared, fast.delay, fast.dt, fast.equations);
            lastMessage = "Model identified (servo faster than loop, tau~0)";
            return;
        }

        if (!(best.alpha > 0.0 && best.alpha < 1.0)) {
            lastMessage = "alpha out of (0,1) (alpha=" + format(best.alpha)
                    + "); check servo/encoder direction";
            return;
        }
        double tau = -best.dt / Math.log(best.alpha);
        double k = best.beta / (1.0 - best.alpha);
        if (!Double.isFinite(tau) || !Double.isFinite(k)
                || k <= 0.0 || tau < 0.5 * best.dt || tau > MAX_TAU) {
            lastMessage = "Identified model invalid (tau=" + format(tau)
                    + ", K=" + format(k) + ")";
            return;
        }
        if (best.rSquared < MIN_R2) {
            lastMessage = "Fit quality too low (R2=" + format(best.rSquared) + ")";
            return;
        }

        lastModel = new Model(tau, k, best.rSquared, best.delay, best.dt, best.equations);
        lastMessage = "Model identified";
    }

    /** Least squares on v[k] = beta*u[k-1-delay] + gamma (pure integrator, tau ~ 0). */
    private Fit fitIntegrator(double[] vel, boolean[] velOk, int delay) {
        int start = 2 + MAX_DELAY_SAMPLES;
        double su = 0.0, sy = 0.0, suu = 0.0, suy = 0.0, dtSum = 0.0;
        int n = 0;
        for (int k = start; k < sampleCount; k++) {
            if (!velOk[k]) {
                continue;
            }
            double u = power[k - 1 - delay];
            double y = vel[k];
            su += u;
            sy += y;
            suu += u * u;
            suy += u * y;
            dtSum += time[k] - time[k - 1];
            n++;
        }
        if (n < MIN_EQUATIONS) {
            return null;
        }
        double det = n * suu - su * su;
        if (Math.abs(det) < 1e-9) {
            return null;
        }
        double beta = (n * suy - su * sy) / det;
        double gamma = (sy - beta * su) / n;

        double yMean = sy / n;
        double sse = 0.0, sst = 0.0;
        for (int k = start; k < sampleCount; k++) {
            if (!velOk[k]) {
                continue;
            }
            double err = vel[k] - (beta * power[k - 1 - delay] + gamma);
            double centered = vel[k] - yMean;
            sse += err * err;
            sst += centered * centered;
        }
        if (sst < 1e-12) {
            return null;
        }
        double r2 = Math.max(0.0, Math.min(1.0, 1.0 - sse / sst));
        return new Fit(0.0, beta, gamma, r2, dtSum / n, delay, n);
    }

    /** Least squares on v[k] = alpha*v[k-1] + beta*u[k-1-delay] + gamma. */
    private Fit fitArx(double[] vel, boolean[] velOk, int delay) {
        // Common start index so every delay is scored on the same equations.
        int start = 2 + MAX_DELAY_SAMPLES;
        double[][] m = new double[3][4];
        int n = 0;
        double ySum = 0.0;
        double dtSum = 0.0;

        for (int k = start; k < sampleCount; k++) {
            if (!velOk[k] || !velOk[k - 1]) {
                continue;
            }
            double[] x = {vel[k - 1], power[k - 1 - delay], 1.0};
            double y = vel[k];
            for (int r = 0; r < 3; r++) {
                m[r][3] += x[r] * y;
                for (int c = 0; c < 3; c++) {
                    m[r][c] += x[r] * x[c];
                }
            }
            ySum += y;
            dtSum += time[k] - time[k - 1];
            n++;
        }
        if (n < MIN_EQUATIONS) {
            return null;
        }

        double[] coef = solve3(m);
        if (coef == null) {
            return null;
        }

        double yMean = ySum / n;
        double sse = 0.0;
        double sst = 0.0;
        for (int k = start; k < sampleCount; k++) {
            if (!velOk[k] || !velOk[k - 1]) {
                continue;
            }
            double predicted = coef[0] * vel[k - 1] + coef[1] * power[k - 1 - delay] + coef[2];
            double err = vel[k] - predicted;
            double centered = vel[k] - yMean;
            sse += err * err;
            sst += centered * centered;
        }
        if (sst < 1e-12) {
            return null;
        }
        double r2 = Math.max(0.0, Math.min(1.0, 1.0 - sse / sst));
        return new Fit(coef[0], coef[1], coef[2], r2, dtSum / n, delay, n);
    }

    /** Gauss-Jordan with partial pivoting on a 3x4 augmented matrix. */
    private static double[] solve3(double[][] a) {
        for (int pivot = 0; pivot < 3; pivot++) {
            int best = pivot;
            for (int row = pivot + 1; row < 3; row++) {
                if (Math.abs(a[row][pivot]) > Math.abs(a[best][pivot])) {
                    best = row;
                }
            }
            if (Math.abs(a[best][pivot]) < 1e-9) {
                return null;
            }
            double[] swap = a[pivot];
            a[pivot] = a[best];
            a[best] = swap;

            double divisor = a[pivot][pivot];
            for (int col = pivot; col < 4; col++) {
                a[pivot][col] /= divisor;
            }
            for (int row = 0; row < 3; row++) {
                if (row == pivot) {
                    continue;
                }
                double factor = a[row][pivot];
                for (int col = pivot; col < 4; col++) {
                    a[row][col] -= factor * a[pivot][col];
                }
            }
        }
        return new double[] {a[0][3], a[1][3], a[2][3]};
    }

    // ===== Gain design =====

    private static Design design(Model model, double wnRequested) {
        double deadTime = (model.delaySamples + 1) * model.dt;
        double wnCap = WN_DELAY_FACTOR / deadTime;
        double wn = Math.min(wnRequested, wnCap);

        double dRaw = (2.0 * DESIRED_DAMPING * wn * model.tau - 1.0) / model.k;
        double p;
        double d;
        if (dRaw >= 0.0) {
            // tau 夠大：照二階極點配置設計 PD。
            p = model.tau * wn * wn / model.k;
            d = dRaw;
        } else {
            // tau 很小（servo 幾乎瞬間反應），plant 近似純積分 K/s。
            // 這時 tau*wn^2/K 會給出極小的 P，閉迴路會慢到不能用。
            // 改用積分型 SIMC：P = 1 / (K * (Tc + 死區時間))，Tc = 1/wn，D = 0。
            p = 1.0 / (model.k * (1.0 / wn + deadTime));
            d = 0.0;
        }
        double zeta = (1.0 + model.k * d) / (2.0 * Math.sqrt(model.k * p * model.tau));
        return new Design(p, d, wn, zeta, dRaw < 0.0, wn < wnRequested);
    }

    // ===== Telemetry =====

    private void addTelemetry(SwerveSubsystem swerve, double loopMs) {
        SwerveModule module = selectedModule(swerve);
        telemetry.addData("Module", selection.label);
        telemetry.addData("Mode", running ? "RUNNING" : "READY");
        telemetry.addData("Angle", "%.1f deg", Math.toDegrees(module.getCurrentAngleRad()));
        telemetry.addData("Output", "%.3f", module.getTurningOutput());
        telemetry.addData("Samples", sampleCount);
        telemetry.addData("Loop", "%.1f ms", loopMs);
        telemetry.addData("Requested wn", "%.1f rad/s", requestedWn);

        if (running) {
            telemetry.addData("Time", "%.1f / %.1f s", testTimer.seconds(), TEST_TOTAL_SECONDS);
            telemetry.addData("Target", "%.1f deg", Math.toDegrees(targetAngleRad));
            return;
        }

        if (!lastMessage.isEmpty()) {
            telemetry.addData("Result", lastMessage);
        } else {
            telemetry.addLine("Press A to start; robot must be lifted.");
        }

        if (lastModel != null) {
            Design design = design(lastModel, requestedWn);
            telemetry.addData("Identified K", "%.3f rad/s per power", lastModel.k);
            telemetry.addData("Identified tau", "%.4f s", lastModel.tau);
            telemetry.addData("Fit R2 / equations", "%.3f / %d", lastModel.rSquared, lastModel.equations);
            telemetry.addData("Mean dt / delay", "%.1f ms / %d samples",
                    lastModel.dt * 1000.0, lastModel.delaySamples);
            telemetry.addData("wn used", "%.1f rad/s%s", design.wnUsed,
                    design.wnCapped ? " (capped by delay)" : "");
            telemetry.addData("Suggested " + selection.label + " TurnP", "%.5f", design.p);
            telemetry.addData("Suggested " + selection.label + " TurnD", "%.5f%s", design.d,
                    design.dClamped ? " (integrator-like plant, P-only)" : "");
            if (Double.isFinite(design.zeta)) {
                telemetry.addData("Predicted zeta", "%.2f", design.zeta);
            } else {
                telemetry.addData("Predicted zeta", "first-order (no overshoot)");
            }
            telemetry.addLine("Validate on the robot, then copy to this pod's SwerveTuning / Constants TurnP, TurnD.");
        }
    }

    private static String format(double value) {
        return String.format(java.util.Locale.US, "%.4f", value);
    }

    // ===== Module selection =====

    private SwerveModule selectedModule(SwerveSubsystem swerve) {
        switch (selection) {
            case FR:
                return swerve.getFrontRight();
            case BL:
                return swerve.getBackLeft();
            case BR:
                return swerve.getBackRight();
            case FL:
            default:
                return swerve.getFrontLeft();
        }
    }

    private void stopUnselected(SwerveSubsystem swerve) {
        SwerveModule selected = selectedModule(swerve);
        SwerveModule[] all = {
                swerve.getFrontLeft(), swerve.getFrontRight(),
                swerve.getBackLeft(), swerve.getBackRight()
        };
        for (SwerveModule module : all) {
            if (module != selected) {
                module.stop();
            }
        }
    }

    private Selection nextSelection(Selection value) {
        Selection[] values = Selection.values();
        return values[(value.ordinal() + 1) % values.length];
    }

    private Selection previousSelection(Selection value) {
        Selection[] values = Selection.values();
        return values[(value.ordinal() + values.length - 1) % values.length];
    }

    // ===== Data holders =====

    private static final class Fit {
        final double alpha;
        final double beta;
        final double gamma;
        final double rSquared;
        final double dt;
        final int delay;
        final int equations;

        Fit(double alpha, double beta, double gamma, double rSquared,
            double dt, int delay, int equations) {
            this.alpha = alpha;
            this.beta = beta;
            this.gamma = gamma;
            this.rSquared = rSquared;
            this.dt = dt;
            this.delay = delay;
            this.equations = equations;
        }
    }

    private static final class Model {
        final double tau;
        final double k;
        final double rSquared;
        final int delaySamples;
        final double dt;
        final int equations;

        Model(double tau, double k, double rSquared, int delaySamples, double dt, int equations) {
            this.tau = tau;
            this.k = k;
            this.rSquared = rSquared;
            this.delaySamples = delaySamples;
            this.dt = dt;
            this.equations = equations;
        }
    }

    private static final class Design {
        final double p;
        final double d;
        final double wnUsed;
        final double zeta;
        final boolean dClamped;
        final boolean wnCapped;

        Design(double p, double d, double wnUsed, double zeta,
               boolean dClamped, boolean wnCapped) {
            this.p = p;
            this.d = d;
            this.wnUsed = wnUsed;
            this.zeta = zeta;
            this.dClamped = dClamped;
            this.wnCapped = wnCapped;
        }
    }
}