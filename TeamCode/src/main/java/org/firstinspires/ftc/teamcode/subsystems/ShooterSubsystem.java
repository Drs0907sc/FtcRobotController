package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.math.MathUtil;

import java.util.Locale;

/**
 * Shooter subsystem controlling the flywheel motor and hood servo.
 * Includes:
 * - Voltage-compensated kS + kV + kA + kP controller with Bang-Bang spin-up/recovery boost
 * - Optional native DcMotorEx.setVelocity() fallback mode
 * - Built-in non-blocking 3-step Automated Flywheel SysId state machine (kS, kV, kA, kP)
 */
public class ShooterSubsystem {

    public enum SysIdState {
        IDLE,
        STEP_LOW_SETTLE,
        STEP_LOW_SAMPLE,
        STEP_MID_SETTLE,
        STEP_MID_SAMPLE,
        STEP_HIGH_ACCEL,
        STEP_HIGH_SAMPLE,
        COMPLETE
    }

    private final RobotHardware hw;
    private final RobotConfig cfg;

    private double targetVelocityTicksPerSec = 0.0;
    private double targetHoodPos = 0.35;
    private double velocityTrimTicksPerSec = 0.0;
    private double hoodTrim = 0.0;

    private double lastTargetVel = 0.0;
    private double filteredFlywheelVel = 0.0;
    private double lastCommandVolts = 0.0;

    private double settledTimerSec = 0.0;
    private double hoodMoveTimerSec = 0.0;
    private double lastCommandedHoodPos = -1.0;

    // Automated SysId State Machine
    private SysIdState sysIdState = SysIdState.IDLE;
    private double sysIdTimer = 0.0;
    private final double[] sysIdVolts = new double[]{3.5, 7.0, 10.5};
    private final double[] sysIdMeanVel = new double[3];
    private double sysIdSampleSum = 0.0;
    private int sysIdSampleCount = 0;
    private double sysIdPrevVel = 0.0;
    private double sysIdPeakAccel = 0.0;
    private String sysIdSummary = "Not run yet";

    public ShooterSubsystem(RobotHardware hw, RobotConfig cfg) {
        this.hw = hw;
        this.cfg = cfg;
    }

    public void init() {
        targetVelocityTicksPerSec = 0.0;
        targetHoodPos = MathUtil.clamp(cfg.hoodIdlePos, cfg.hoodMinPos, cfg.hoodMaxPos);
        applyHoodServo(targetHoodPos);
        hw.flywheelMotor.setPower(0.0);
        settledTimerSec = 0.0;
    }

    public void setShotParameters(double velocityTicksPerSec, double hoodPos) {
        this.targetVelocityTicksPerSec = MathUtil.clamp(
                velocityTicksPerSec + velocityTrimTicksPerSec, 0.0, cfg.flywheelMaxTicksPerSec);
        this.targetHoodPos = MathUtil.clamp(hoodPos + hoodTrim, cfg.hoodMinPos, cfg.hoodMaxPos);
    }

    public void setIdle(boolean keepSpinningIdle) {
        this.targetVelocityTicksPerSec = keepSpinningIdle ? cfg.flywheelIdleTicksPerSec : 0.0;
        this.targetHoodPos = MathUtil.clamp(cfg.hoodIdlePos, cfg.hoodMinPos, cfg.hoodMaxPos);
    }

    public void stopFlywheel() {
        this.targetVelocityTicksPerSec = 0.0;
        lastCommandVolts = 0.0;
        hw.flywheelMotor.setPower(0.0);
        settledTimerSec = 0.0;
    }

    public void addVelocityTrim(double deltaTicksPerSec) {
        velocityTrimTicksPerSec = MathUtil.clamp(velocityTrimTicksPerSec + deltaTicksPerSec, -500.0, 500.0);
    }

    public void addHoodTrim(double deltaPos) {
        hoodTrim = MathUtil.clamp(hoodTrim + deltaPos, -0.25, 0.25);
    }

    public double getVelocityTrimTicksPerSec() {
        return velocityTrimTicksPerSec;
    }

    public double getHoodTrim() {
        return hoodTrim;
    }

    public void startAutoSysId() {
        sysIdState = SysIdState.STEP_LOW_SETTLE;
        sysIdTimer = 0.0;
        sysIdSampleSum = 0.0;
        sysIdSampleCount = 0;
        sysIdPeakAccel = 0.0;
        sysIdSummary = "Running Step 1 (3.5V)...";
    }

    public void cancelAutoSysId() {
        sysIdState = SysIdState.IDLE;
        stopFlywheel();
        sysIdSummary = "SysId cancelled";
    }

    public boolean isSysIdRunning() {
        return sysIdState != SysIdState.IDLE && sysIdState != SysIdState.COMPLETE;
    }

    public SysIdState getSysIdState() {
        return sysIdState;
    }

    public String getSysIdSummary() {
        return sysIdSummary;
    }

    public void update(double dtSec) {
        double dt = MathUtil.clamp(dtSec, 1e-4, 0.1);
        double rawVel = hw.flywheelMotor.velocityTicksPerSec;
        filteredFlywheelVel = 0.55 * rawVel + 0.45 * filteredFlywheelVel;

        if (isSysIdRunning()) {
            updateSysId(dt);
            return;
        }

        // Hood servo tracking + settle timer
        double clampedHood = MathUtil.clamp(targetHoodPos, cfg.hoodMinPos, cfg.hoodMaxPos);
        if (lastCommandedHoodPos < 0.0 || Math.abs(clampedHood - lastCommandedHoodPos) > 0.035) {
            hoodMoveTimerSec = 0.14;
        } else {
            hoodMoveTimerSec = Math.max(0.0, hoodMoveTimerSec - dt);
        }
        applyHoodServo(clampedHood);
        lastCommandedHoodPos = clampedHood;

        // Flywheel speed control
        if (targetVelocityTicksPerSec <= 1.0) {
            lastCommandVolts = 0.0;
            hw.flywheelMotor.setPower(0.0);
            settledTimerSec = 0.0;
            lastTargetVel = 0.0;
            return;
        }

        if (!cfg.useCustomFlywheelControl && hw.flywheelMotor.motorEx != null) {
            try {
                hw.flywheelMotor.motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                hw.flywheelMotor.motorEx.setVelocity(targetVelocityTicksPerSec);
                lastCommandVolts = 0.0;
            } catch (Throwable ignored) {
            }
        } else {
            if (hw.flywheelMotor.motor != null
                    && hw.flywheelMotor.motor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                try {
                    hw.flywheelMotor.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                } catch (Throwable ignored) {
                }
            }

            double err = targetVelocityTicksPerSec - filteredFlywheelVel;
            double volts;
            if (err > cfg.flywheelBangBangErrorThreshold) {
                // Full-power Bang-Bang boost for ultra-fast inter-shot RPM recovery
                volts = hw.getBatteryVoltage();
            } else if (err < -cfg.flywheelBangBangErrorThreshold * 1.5) {
                // Coast down gently without stalling or reversing flywheel
                volts = 0.0;
            } else {
                double accelFeed = (targetVelocityTicksPerSec - lastTargetVel) / dt;
                double ff = cfg.flywheelKs + cfg.flywheelKv * targetVelocityTicksPerSec + cfg.flywheelKa * accelFeed;
                volts = MathUtil.clamp(ff + cfg.flywheelKp * err, 0.0, hw.getBatteryVoltage());
            }
            lastCommandVolts = volts;
            hw.flywheelMotor.setVolts(volts, hw.getBatteryVoltage());
        }

        lastTargetVel = targetVelocityTicksPerSec;

        if (Math.abs(targetVelocityTicksPerSec - filteredFlywheelVel) <= cfg.flywheelReadyToleranceTicksPerSec) {
            settledTimerSec += dt;
        } else {
            settledTimerSec = 0.0;
        }
    }

    private void updateSysId(double dt) {
        sysIdTimer += dt;
        switch (sysIdState) {
            case STEP_LOW_SETTLE:
                hw.flywheelMotor.setVolts(sysIdVolts[0], hw.getBatteryVoltage());
                if (sysIdTimer >= 1.8) {
                    sysIdTimer = 0.0;
                    sysIdSampleSum = 0.0;
                    sysIdSampleCount = 0;
                    sysIdState = SysIdState.STEP_LOW_SAMPLE;
                }
                break;
            case STEP_LOW_SAMPLE:
                hw.flywheelMotor.setVolts(sysIdVolts[0], hw.getBatteryVoltage());
                sysIdSampleSum += filteredFlywheelVel;
                sysIdSampleCount++;
                if (sysIdTimer >= 0.9) {
                    sysIdMeanVel[0] = sysIdSampleSum / Math.max(1, sysIdSampleCount);
                    sysIdTimer = 0.0;
                    sysIdState = SysIdState.STEP_MID_SETTLE;
                    sysIdSummary = "Running Step 2 (7.0V)...";
                }
                break;
            case STEP_MID_SETTLE:
                hw.flywheelMotor.setVolts(sysIdVolts[1], hw.getBatteryVoltage());
                if (sysIdTimer >= 1.6) {
                    sysIdTimer = 0.0;
                    sysIdSampleSum = 0.0;
                    sysIdSampleCount = 0;
                    sysIdState = SysIdState.STEP_MID_SAMPLE;
                }
                break;
            case STEP_MID_SAMPLE:
                hw.flywheelMotor.setVolts(sysIdVolts[1], hw.getBatteryVoltage());
                sysIdSampleSum += filteredFlywheelVel;
                sysIdSampleCount++;
                if (sysIdTimer >= 0.9) {
                    sysIdMeanVel[1] = sysIdSampleSum / Math.max(1, sysIdSampleCount);
                    sysIdTimer = 0.0;
                    sysIdPrevVel = filteredFlywheelVel;
                    sysIdPeakAccel = 0.0;
                    sysIdState = SysIdState.STEP_HIGH_ACCEL;
                    sysIdSummary = "Running Step 3 (10.5V) + measuring kA...";
                }
                break;
            case STEP_HIGH_ACCEL:
                hw.flywheelMotor.setVolts(sysIdVolts[2], hw.getBatteryVoltage());
                double accel = (filteredFlywheelVel - sysIdPrevVel) / dt;
                if (accel > sysIdPeakAccel && sysIdTimer > 0.04) {
                    sysIdPeakAccel = accel;
                }
                sysIdPrevVel = filteredFlywheelVel;
                if (sysIdTimer >= 1.5) {
                    sysIdTimer = 0.0;
                    sysIdSampleSum = 0.0;
                    sysIdSampleCount = 0;
                    sysIdState = SysIdState.STEP_HIGH_SAMPLE;
                }
                break;
            case STEP_HIGH_SAMPLE:
                hw.flywheelMotor.setVolts(sysIdVolts[2], hw.getBatteryVoltage());
                sysIdSampleSum += filteredFlywheelVel;
                sysIdSampleCount++;
                if (sysIdTimer >= 0.9) {
                    sysIdMeanVel[2] = sysIdSampleSum / Math.max(1, sysIdSampleCount);
                    finishSysIdRegression();
                    stopFlywheel();
                    sysIdState = SysIdState.COMPLETE;
                }
                break;
            default:
                break;
        }
    }

    private void finishSysIdRegression() {
        // Fit V = kS + kV * vel over 3 steady-state points
        double sumX = 0.0, sumY = 0.0, sumXX = 0.0, sumXY = 0.0;
        for (int i = 0; i < 3; i++) {
            double x = sysIdMeanVel[i];
            double y = sysIdVolts[i];
            sumX += x;
            sumY += y;
            sumXX += x * x;
            sumXY += x * y;
        }
        double denom = 3.0 * sumXX - sumX * sumX;
        if (Math.abs(denom) > 1e-6 && sysIdMeanVel[2] > sysIdMeanVel[0] + 50.0) {
            double kv = (3.0 * sumXY - sumX * sumY) / denom;
            double ks = (sumY - kv * sumX) / 3.0;
            cfg.flywheelKv = MathUtil.clamp(kv, 0.0002, 0.05);
            cfg.flywheelKs = MathUtil.clamp(ks, 0.0, 2.5);

            // Estimate kA from transient voltage headroom at start of Step 3
            double vAccelAvailable = Math.max(0.5,
                    sysIdVolts[2] - cfg.flywheelKs - cfg.flywheelKv * sysIdMeanVel[1]);
            if (sysIdPeakAccel > 50.0) {
                cfg.flywheelKa = MathUtil.clamp(vAccelAvailable / sysIdPeakAccel, 0.00005, 0.01);
            }
            // Optimal proportional gain scaled to Kv
            cfg.flywheelKp = MathUtil.clamp(cfg.flywheelKv * 2.2, 0.001, 0.04);
            // Extrapolate max ticks/sec at 11.8V
            cfg.flywheelMaxTicksPerSec = MathUtil.clamp(
                    (11.8 - cfg.flywheelKs) / Math.max(1e-5, cfg.flywheelKv), 1200.0, 6000.0);

            sysIdSummary = String.format(Locale.US,
                    "DONE! kS=%.3f kV=%.5f kA=%.5f kP=%.5f max=%.0f",
                    cfg.flywheelKs, cfg.flywheelKv, cfg.flywheelKa, cfg.flywheelKp, cfg.flywheelMaxTicksPerSec);
        } else {
            sysIdSummary = String.format(Locale.US,
                    "SysId invalid velocities (%.0f, %.0f, %.0f). Check flywheelMotorReversed!",
                    sysIdMeanVel[0], sysIdMeanVel[1], sysIdMeanVel[2]);
        }
    }

    private void applyHoodServo(double pos) {
        if (hw.hoodServo != null) {
            try {
                hw.hoodServo.setPosition(MathUtil.clamp(pos, 0.0, 1.0));
            } catch (Throwable ignored) {
            }
        }
    }

    public double getTargetVelocityTicksPerSec() {
        return targetVelocityTicksPerSec;
    }

    public double getCurrentVelocityTicksPerSec() {
        return filteredFlywheelVel;
    }

    public double getVelocityErrorTicksPerSec() {
        return targetVelocityTicksPerSec - filteredFlywheelVel;
    }

    public double getTargetHoodPos() {
        return targetHoodPos;
    }

    public double getLastCommandVolts() {
        return lastCommandVolts;
    }

    public boolean isReadyToShoot() {
        return targetVelocityTicksPerSec > 100.0
                && settledTimerSec >= 0.04
                && hoodMoveTimerSec <= 0.001;
    }
}
