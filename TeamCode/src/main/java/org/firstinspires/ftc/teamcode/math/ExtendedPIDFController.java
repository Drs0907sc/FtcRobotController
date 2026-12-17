package org.firstinspires.ftc.teamcode.math;

/**
 * Discrete-time voltage-space PIDF controller with:
 * - Zero-kick velocity-based derivative term (tracks moving setpoints cleanly!)
 * - Low-pass filtered derivative measurement
 * - Conditional integral zone (iZone) with anti-windup clamping and optional zero-crossing reset
 * - Static friction (kS), velocity (kV), and acceleration (kA) feedforward
 */
public class ExtendedPIDFController {

    private double kP;
    private double kI;
    private double kD;
    private double kS;
    private double kV;
    private double kA;

    private double iZone = Double.POSITIVE_INFINITY;
    private double maxIntegralVolts = 2.0;
    private boolean resetIOnZeroCross = true;
    private double dFilterAlpha = 0.35;
    private double errorDeadband = 0.0;

    private double integralSum = 0.0;
    private double filteredMeasVel = 0.0;
    private double lastError = 0.0;
    private double lastMeasurement = 0.0;
    private boolean hasLastState = false;

    public ExtendedPIDFController(double kP, double kI, double kD, double kS, double kV, double kA) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
    }

    public void setGains(double kP, double kI, double kD, double kS, double kV, double kA) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
    }

    public void setIntegralOptions(double iZone, double maxIntegralVolts, boolean resetOnZeroCross) {
        this.iZone = Math.max(0.0, iZone);
        this.maxIntegralVolts = Math.max(0.0, maxIntegralVolts);
        this.resetIOnZeroCross = resetOnZeroCross;
    }

    public void setDerivativeFilterAlpha(double alpha) {
        this.dFilterAlpha = MathUtil.clamp(alpha, 0.05, 1.0);
    }

    public void setErrorDeadband(double errorDeadband) {
        this.errorDeadband = Math.max(0.0, errorDeadband);
    }

    public void reset() {
        integralSum = 0.0;
        filteredMeasVel = 0.0;
        lastError = 0.0;
        lastMeasurement = 0.0;
        hasLastState = false;
    }

    /**
     * Computes voltage command using explicit measurement velocity (or estimated dMeas/dt if NaN).
     */
    public double calculate(double measurement, double measurementVel,
                            double setpoint, double setpointVel, double setpointAcc, double dtSec) {
        double dt = Math.max(1e-4, dtSec);
        double error = setpoint - measurement;

        double measVel = measurementVel;
        if (Double.isNaN(measVel)) {
            measVel = hasLastState ? (measurement - lastMeasurement) / dt : 0.0;
        }
        if (!hasLastState) {
            filteredMeasVel = measVel;
        } else {
            filteredMeasVel = dFilterAlpha * measVel + (1.0 - dFilterAlpha) * filteredMeasVel;
        }

        if (resetIOnZeroCross && hasLastState && (error * lastError < 0.0)) {
            integralSum = 0.0;
        }

        if (Math.abs(error) <= iZone && Math.abs(error) > errorDeadband && kI > 0.0) {
            integralSum += error * dt;
            double maxSum = maxIntegralVolts / Math.max(1e-9, kI);
            integralSum = MathUtil.clamp(integralSum, -maxSum, maxSum);
        } else if (Math.abs(error) > iZone) {
            integralSum = 0.0;
        }

        double pTerm = kP * error;
        double iTerm = kI * integralSum;
        double dTerm = kD * (setpointVel - filteredMeasVel);

        double ff = kV * setpointVel + kA * setpointAcc;
        double driveDir = (Math.abs(setpointVel) > 1e-4) ? setpointVel : (pTerm + iTerm);
        double sTerm = (Math.abs(error) > errorDeadband || Math.abs(setpointVel) > 1e-4)
                ? Math.copySign(kS, driveDir)
                : 0.0;
        if (Math.abs(driveDir) < 1e-6) {
            sTerm = 0.0;
        }

        lastError = error;
        lastMeasurement = measurement;
        hasLastState = true;

        return pTerm + iTerm + dTerm + ff + sTerm;
    }

    public double getLastError() {
        return lastError;
    }
}
