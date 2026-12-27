package org.firstinspires.ftc.teamcode.arch.utils;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class PIDFController {
    public double kP;
    public double kI;
    public double kD;
    public double kF;

    private double minOutput = -1.0;
    private double maxOutput = 1.0;
    private double integralLimit = Double.POSITIVE_INFINITY;
    private double minDt = 0.001;
    private double maxDt = 0.10;

    private final ElapsedTime timer = new ElapsedTime();
    private double integral = 0.0;
    private double lastMeasurement = 0.0;
    private boolean hasLastMeasurement = false;
    private double lastError = 0.0;
    private double lastOutput = 0.0;

    public PIDFController(double kP, double kI, double kD) {
        this(kP, kI, kD, 0.0);
    }

    public PIDFController(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
    }

    public PIDFController setCoefficients(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        return this;
    }

    public PIDFController setOutputRange(double minOutput, double maxOutput) {
        if (minOutput <= maxOutput) {
            this.minOutput = minOutput;
            this.maxOutput = maxOutput;
        }
        return this;
    }

    public PIDFController setIntegralLimit(double integralLimit) {
        this.integralLimit = Math.max(0.0, integralLimit);
        return this;
    }

    public double calculate(double target, double current) {
        double dtSeconds = timer.seconds();
        timer.reset();
        return calculate(target, current, dtSeconds);
    }

    public double calculate(double target, double current, double dtSeconds) {
        if (!Double.isFinite(target) || !Double.isFinite(current)) {
            reset();
            return 0.0;
        }

        double dt = Double.isFinite(dtSeconds) ? Range.clip(dtSeconds, minDt, maxDt) : minDt;
        double error = target - current;

        // 對量測值微分，避免改變 target 時出現微分突波 (derivative kick)
        double derivative = hasLastMeasurement ? -(current - lastMeasurement) / dt : 0.0;
        lastMeasurement = current;
        hasLastMeasurement = true;

        double proposedIntegral = Double.isFinite(integralLimit)
                ? Range.clip(integral + error * dt, -integralLimit, integralLimit)
                : integral + error * dt;
        double proposedOutput = kF * target + kP * error + kI * proposedIntegral + kD * derivative;

        // Anti-windup：輸出飽和且誤差持續往飽和方向累積時暫停積分
        boolean saturatedHigh = proposedOutput > maxOutput && error > 0;
        boolean saturatedLow = proposedOutput < minOutput && error < 0;
        if (!saturatedHigh && !saturatedLow) {
            integral = proposedIntegral;
        }

        double rawOutput = kF * target + kP * error + kI * integral + kD * derivative;
        lastOutput = Range.clip(rawOutput, minOutput, maxOutput);
        lastError = error;
        return lastOutput;
    }

    public void reset() {
        timer.reset();
        integral = 0.0;
        lastMeasurement = 0.0;
        hasLastMeasurement = false;
        lastError = 0.0;
        lastOutput = 0.0;
    }

    public double getError() {
        return lastError;
    }

    public double getIntegral() {
        return integral;
    }

    public double getLastOutput() {
        return lastOutput;
    }
}
