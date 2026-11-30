package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.SwerveTuning;
import org.firstinspires.ftc.teamcode.dashboard.SwerveDashboardTelemetry;
import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;
import org.firstinspires.ftc.teamcode.swerveutil.SwerveMath;

import java.util.ArrayList;
import java.util.List;

/**
 * Foresight-style system identification for the swerve turning loop.
 *
 * <p>This OpMode deliberately uses only the existing public SwerveModule and
 * SwerveSubsystem APIs. It applies a small alternating angle step through the
 * existing turning PID, records the actual servo output and wheel angle, then
 * identifies the first-order angular-velocity model:</p>
 *
 * <pre>
 *     omega_dot = a * omega + b * servoPower + c
 *     tau       = -1 / a
 *     K         = b * tau
 * </pre>
 *
 * <p>The resulting gains are recommendations. The test restores all
 * SwerveTuning values when it finishes; copy the displayed values into your
 * normal tuning after checking the robot response.</p>
 */
@TeleOp(name = "Swerve AutoTune PID", group = "Swerve Diagnostics")
public class AutotunePid extends LinearOpMode {
    private enum Selection {
        FL("FL"), FR("FR"), BL("BL"), BR("BR");

        final String label;

        Selection(String label) {
            this.label = label;
        }
    }

    private static final double TEST_POWER_GAIN = 0.25;
    private static final double TEST_STEP_DEGREES = 45.0;
    private static final double TEST_PHASE_SECONDS = 1.0;
    private static final double TEST_TOTAL_SECONDS = 8.0;
    private static final double DESIRED_DAMPING = 0.70;
    private static final double DESIRED_NATURAL_FREQUENCY = 4.0;
    private static final int MAX_SAMPLES = 1200;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime testTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final List<Sample> samples = new ArrayList<>();

    private Selection selection = Selection.FL;
    private boolean running;
    private boolean lastA;
    private boolean lastB;
    private boolean lastLeftBumper;
    private boolean lastRightBumper;
    private double centerAngleRad;
    private double targetAngleRad;
    private int phase;
    private double previousAngleRad;
    private double previousVelocityRadPerSecond;
    private long previousSampleTimeNs;
    private TuneResult lastResult;

    private double savedTurnP;
    private double savedTurnI;
    private double savedTurnD;
    private double savedTurnMaxOutput;
    private double savedTurnDeadbandDeg;
    private boolean tuningSaved;

    @Override
    public void runOpMode() {
        SwerveSubsystem swerve = new SwerveSubsystem(hardwareMap, false);
        SwerveDashboardTelemetry dashboard = new SwerveDashboardTelemetry();

        telemetry.addLine("Swerve turning AutoTune");
        telemetry.addLine("Robot must be lifted; drive motors remain at zero.");
        telemetry.addLine("A: start test   B: abort   LB/RB: choose module");
        telemetry.addLine("Test uses an alternating +/-45 degree target step.");
        telemetry.update();
        waitForStart();

        swerve.periodic();
        previousAngleRad = selectedModule(swerve).getCurrentAngleRad();
        loopTimer.reset();

        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            handleButtons(swerve);
            swerve.periodic();

            if (running) {
                updateTest(swerve);
            } else {
                selectedModule(swerve).stop();
                swerve.stopDriveMotorsOnly();
            }

            addTelemetry(swerve, loopMs);
            dashboard.send(telemetry, swerve, loopMs, 0.0, 0.0, 0.0);
            telemetry.update();
            idle();
        }

        restoreTuning();
        swerve.stopModules();
    }

    private void handleButtons(SwerveSubsystem swerve) {
        if (!running) {
            if (gamepad1.left_bumper && !lastLeftBumper) {
                selection = previousSelection(selection);
                lastResult = null;
            }
            if (gamepad1.right_bumper && !lastRightBumper) {
                selection = nextSelection(selection);
                lastResult = null;
            }
            if (gamepad1.a && !lastA) {
                startTest(swerve);
            }
        }

        if (running && gamepad1.b && !lastB) {
            abortTest(swerve);
        }

        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastLeftBumper = gamepad1.left_bumper;
        lastRightBumper = gamepad1.right_bumper;
    }

    private void startTest(SwerveSubsystem swerve) {
        SwerveModule module = selectedModule(swerve);
        swerve.periodic();
        if (!module.isSafeToCommand()) {
            lastResult = TuneResult.failure("Encoder is not in a safe state");
            return;
        }

        saveTuning();
        SwerveTuning.turnP = TEST_POWER_GAIN;
        SwerveTuning.turnI = 0.0;
        SwerveTuning.turnD = 0.0;
        SwerveTuning.turnDeadbandDeg = 0.0;
        SwerveTuning.turnMaxOutput = Math.min(savedTurnMaxOutput, 0.80);

        centerAngleRad = module.getCurrentAngleRad();
        targetAngleRad = centerAngleRad + Math.toRadians(TEST_STEP_DEGREES);
        phase = 0;
        samples.clear();
        previousAngleRad = centerAngleRad;
        previousVelocityRadPerSecond = 0.0;
        previousSampleTimeNs = System.nanoTime();
        testTimer.reset();
        phaseTimer.reset();
        running = true;
    }

    private void updateTest(SwerveSubsystem swerve) {
        SwerveModule module = selectedModule(swerve);
        double elapsed = testTimer.seconds();

        if (elapsed >= TEST_TOTAL_SECONDS) {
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

        module.alignTurningOnly(targetAngleRad, false);
        swerve.stopDriveMotorsOnly();
        recordSample(module);
    }

    private void recordSample(SwerveModule module) {
        if (samples.size() >= MAX_SAMPLES) {
            return;
        }

        long nowNs = System.nanoTime();
        double dt = (nowNs - previousSampleTimeNs) * 1e-9;
        double angleRad = module.getCurrentAngleRad();
        if (dt <= 0.001 || dt > 0.10 || !Double.isFinite(angleRad)) {
            previousSampleTimeNs = nowNs;
            previousAngleRad = angleRad;
            return;
        }

        double rawVelocity = SwerveMath.angleDifferenceRad(angleRad, previousAngleRad) / dt;
        double velocity = 0.80 * previousVelocityRadPerSecond + 0.20 * rawVelocity;
        double acceleration = (velocity - previousVelocityRadPerSecond) / dt;
        double power = module.getTurningOutput();

        if (Double.isFinite(velocity) && Double.isFinite(acceleration)
                && Double.isFinite(power)) {
            samples.add(new Sample(velocity, power, acceleration));
        }

        previousVelocityRadPerSecond = velocity;
        previousAngleRad = angleRad;
        previousSampleTimeNs = nowNs;
    }

    private void finishTest(SwerveSubsystem swerve) {
        selectedModule(swerve).stop();
        restoreTuning();
        running = false;
        lastResult = identifyModel(samples);
    }

    private void abortTest(SwerveSubsystem swerve) {
        selectedModule(swerve).stop();
        restoreTuning();
        samples.clear();
        running = false;
        lastResult = TuneResult.failure("Test aborted");
    }

    private void saveTuning() {
        if (tuningSaved) {
            return;
        }
        savedTurnP = SwerveTuning.turnP;
        savedTurnI = SwerveTuning.turnI;
        savedTurnD = SwerveTuning.turnD;
        savedTurnMaxOutput = SwerveTuning.turnMaxOutput;
        savedTurnDeadbandDeg = SwerveTuning.turnDeadbandDeg;
        tuningSaved = true;
    }

    private void restoreTuning() {
        if (!tuningSaved) {
            return;
        }
        SwerveTuning.turnP = savedTurnP;
        SwerveTuning.turnI = savedTurnI;
        SwerveTuning.turnD = savedTurnD;
        SwerveTuning.turnMaxOutput = savedTurnMaxOutput;
        SwerveTuning.turnDeadbandDeg = savedTurnDeadbandDeg;
        tuningSaved = false;
    }

    private void addTelemetry(SwerveSubsystem swerve, double loopMs) {
        SwerveModule module = selectedModule(swerve);
        telemetry.addData("Module", selection.label);
        telemetry.addData("Mode", running ? "RUNNING" : "READY");
        telemetry.addData("Angle", "%.1f deg", Math.toDegrees(module.getCurrentAngleRad()));
        telemetry.addData("Output", "%.3f", module.getTurningOutput());
        telemetry.addData("Samples", samples.size());
        telemetry.addData("Loop", "%.1f ms", loopMs);
        if (running) {
            telemetry.addData("Time", "%.1f / %.1f s", testTimer.seconds(), TEST_TOTAL_SECONDS);
            telemetry.addData("Target", "%.1f deg", Math.toDegrees(targetAngleRad));
        } else if (lastResult != null) {
            telemetry.addData("Result", lastResult.message);
            if (lastResult.success) {
                telemetry.addData("Identified K", "%.4f rad/s per power", lastResult.k);
                telemetry.addData("Identified tau", "%.4f s", lastResult.tau);
                telemetry.addData("Fit R2", "%.3f", lastResult.rSquared);
                telemetry.addData("Suggested turnP", "%.5f", lastResult.suggestedP);
                telemetry.addData("Suggested turnD", "%.5f", lastResult.suggestedD);
                telemetry.addData("Copy these values to SwerveTuning after validation", "");
            }
        } else {
            telemetry.addLine("Press A to start; robot must be lifted.");
        }
    }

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

    private Selection nextSelection(Selection value) {
        Selection[] values = Selection.values();
        return values[(value.ordinal() + 1) % values.length];
    }

    private Selection previousSelection(Selection value) {
        Selection[] values = Selection.values();
        return values[(value.ordinal() + values.length - 1) % values.length];
    }

    private TuneResult identifyModel(List<Sample> data) {
        if (data.size() < 40) {
            return TuneResult.failure("Too few valid samples");
        }

        Regression regression = new Regression();
        for (Sample sample : data) {
            regression.add(sample.velocity, sample.power, sample.acceleration);
        }
        double[] coefficients = regression.solve();
        if (coefficients == null) {
            return TuneResult.failure("Regression was singular; increase test motion");
        }

        double a = coefficients[0];
        double b = coefficients[1];
        double tau = -1.0 / a;
        double k = b * tau;
        if (!Double.isFinite(tau) || !Double.isFinite(k) || tau <= 0.0 || k <= 0.0) {
            return TuneResult.failure("Identified model is invalid; check servo/encoder direction");
        }

        double suggestedP = tau * DESIRED_NATURAL_FREQUENCY * DESIRED_NATURAL_FREQUENCY / k;
        double suggestedD = (2.0 * DESIRED_DAMPING * tau * DESIRED_NATURAL_FREQUENCY - 1.0) / k;
        suggestedP = clampFinite(suggestedP, 0.0, 5.0);
        suggestedD = clampFinite(suggestedD, 0.0, 2.0);
        return TuneResult.success(tau, k, regression.rSquared(), suggestedP, suggestedD);
    }

    private double clampFinite(double value, double min, double max) {
        if (!Double.isFinite(value)) {
            return min;
        }
        return Math.max(min, Math.min(max, value));
    }

    private static final class Sample {
        final double velocity;
        final double power;
        final double acceleration;

        Sample(double velocity, double power, double acceleration) {
            this.velocity = velocity;
            this.power = power;
            this.acceleration = acceleration;
        }
    }

    private static final class Regression {
        // Model: acceleration = a * velocity + b * power + c.
        private final double[][] normal = new double[3][3];
        private final double[] rhs = new double[3];
        private double meanY;
        private int count;
        private double[] coefficients;
        private final List<Sample> samples = new ArrayList<>();

        void add(double velocity, double power, double acceleration) {
            double[] x = {velocity, power, 1.0};
            for (int row = 0; row < 3; row++) {
                rhs[row] += x[row] * acceleration;
                for (int column = 0; column < 3; column++) {
                    normal[row][column] += x[row] * x[column];
                }
            }
            meanY += acceleration;
            count++;
            samples.add(new Sample(velocity, power, acceleration));
        }

        double[] solve() {
            if (count < 3) {
                return null;
            }
            meanY /= count;
            double[][] matrix = new double[3][4];
            for (int row = 0; row < 3; row++) {
                System.arraycopy(normal[row], 0, matrix[row], 0, 3);
                matrix[row][3] = rhs[row];
            }

            for (int pivot = 0; pivot < 3; pivot++) {
                int best = pivot;
                for (int row = pivot + 1; row < 3; row++) {
                    if (Math.abs(matrix[row][pivot]) > Math.abs(matrix[best][pivot])) {
                        best = row;
                    }
                }
                if (Math.abs(matrix[best][pivot]) < 1e-9) {
                    return null;
                }
                double[] swap = matrix[pivot];
                matrix[pivot] = matrix[best];
                matrix[best] = swap;
                double divisor = matrix[pivot][pivot];
                for (int column = pivot; column < 4; column++) {
                    matrix[pivot][column] /= divisor;
                }
                for (int row = 0; row < 3; row++) {
                    if (row == pivot) {
                        continue;
                    }
                    double factor = matrix[row][pivot];
                    for (int column = pivot; column < 4; column++) {
                        matrix[row][column] -= factor * matrix[pivot][column];
                    }
                }
            }
            coefficients = new double[] {matrix[0][3], matrix[1][3], matrix[2][3]};
            return coefficients;
        }

        double rSquared() {
            if (coefficients == null || count == 0) {
                return 0.0;
            }
            double sumSquaredError = 0.0;
            double sumSquaredTotal = 0.0;
            for (Sample sample : samples) {
                double predicted = coefficients[0] * sample.velocity
                        + coefficients[1] * sample.power + coefficients[2];
                double error = sample.acceleration - predicted;
                double centered = sample.acceleration - meanY;
                sumSquaredError += error * error;
                sumSquaredTotal += centered * centered;
            }
            if (sumSquaredTotal < 1e-12) {
                return 0.0;
            }
            return Math.max(0.0, Math.min(1.0,
                    1.0 - sumSquaredError / sumSquaredTotal));
        }
    }

    private static final class TuneResult {
        final boolean success;
        final String message;
        final double tau;
        final double k;
        final double rSquared;
        final double suggestedP;
        final double suggestedD;

        private TuneResult(boolean success, String message, double tau, double k,
                           double rSquared, double suggestedP, double suggestedD) {
            this.success = success;
            this.message = message;
            this.tau = tau;
            this.k = k;
            this.rSquared = rSquared;
            this.suggestedP = suggestedP;
            this.suggestedD = suggestedD;
        }

        static TuneResult success(double tau, double k, double rSquared,
                                  double suggestedP, double suggestedD) {
            return new TuneResult(true, "Model identified", tau, k, rSquared,
                    suggestedP, suggestedD);
        }

        static TuneResult failure(String message) {
            return new TuneResult(false, message, 0.0, 0.0, 0.0, 0.0, 0.0);
        }
    }
}
