package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.TurretRatioModel;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.math.AsymmetricMotionProfile;
import org.firstinspires.ftc.teamcode.math.ExtendedPIDFController;
import org.firstinspires.ftc.teamcode.math.MathUtil;

/**
 * Modular-ratio Turret subsystem supporting:
 * - Instant switching / live tuning of motor preset, external ratio, or direct ticks/deg
 * - Smart soft-limit wrap-around with hysteresis (prevents seam chattering)
 * - Chassis angular-velocity + line-of-sight angular-velocity feedforward
 * - Asymmetric motion profiling for crisp slews on 0.012 kg*m^2 inertia
 */
public class TurretSubsystem {

    public enum Mode {
        DISABLED_COAST,
        MANUAL_VOLTS,
        ROBOT_RELATIVE_ANGLE,
        FIELD_ANGLE,
        BASKET_LOCK
    }

    private final RobotHardware hw;
    private final RobotConfig cfg;
    private final LocalizationSubsystem loc;

    private final ExtendedPIDFController pidf;
    private final AsymmetricMotionProfile profile = new AsymmetricMotionProfile();

    private Mode mode = Mode.BASKET_LOCK;
    private double zeroOffsetTicks = 0.0;
    private double manualVolts = 0.0;

    private double requestedRobotAngleDeg = 0.0;
    private double requestedFieldAngleDeg = 0.0;
    private double requestedWorldAimDeg = 0.0;
    private double requestedWorldAimVelDegPerSec = 0.0;
    private double trimDeg = 0.0;

    private double currentMechAngleDeg = 0.0;
    private double currentRobotAngleDeg = 0.0;
    private double currentRobotVelDegPerSec = 0.0;
    private double targetMechAngleDeg = 0.0;
    private double targetRobotAngleDeg = 0.0;
    private double targetRobotVelDegPerSec = 0.0;
    private double lastErrorDeg = 0.0;
    private double lastCommandVolts = 0.0;

    public TurretSubsystem(RobotHardware hw, RobotConfig cfg, LocalizationSubsystem loc) {
        this.hw = hw;
        this.cfg = cfg;
        this.loc = loc;
        this.pidf = new ExtendedPIDFController(
                cfg.turretKp, cfg.turretKi, cfg.turretKd, cfg.turretKs, cfg.turretKv, 0.0);
        this.pidf.setIntegralOptions(cfg.turretIZoneDeg, 2.0, true);
        this.pidf.setErrorDeadband(0.20);
    }

    public void init() {
        zeroOffsetTicks = hw.turretMotor.positionTicks;
        updateAngleEstimate();
        profile.reset(currentMechAngleDeg, 0.0);
        targetMechAngleDeg = currentMechAngleDeg;
        targetRobotAngleDeg = currentRobotAngleDeg;
        pidf.reset();
    }

    public void zeroEncoderHere() {
        zeroOffsetTicks = hw.turretMotor.positionTicks;
        updateAngleEstimate();
        profile.reset(currentMechAngleDeg, 0.0);
        targetMechAngleDeg = currentMechAngleDeg;
        targetRobotAngleDeg = currentRobotAngleDeg;
        pidf.reset();
    }

    public void setMode(Mode mode) {
        if (this.mode != mode) {
            this.mode = mode;
            profile.reset(currentMechAngleDeg, currentRobotVelDegPerSec);
            pidf.reset();
        }
    }

    public Mode getMode() {
        return mode;
    }

    public void setManualVolts(double volts) {
        this.mode = Mode.MANUAL_VOLTS;
        this.manualVolts = MathUtil.clamp(volts, -cfg.turretMaxVolts, cfg.turretMaxVolts);
    }

    public void setRobotRelativeTargetDeg(double deg) {
        this.mode = Mode.ROBOT_RELATIVE_ANGLE;
        this.requestedRobotAngleDeg = deg;
    }

    public void setFieldTargetDeg(double fieldDeg) {
        this.mode = Mode.FIELD_ANGLE;
        this.requestedFieldAngleDeg = fieldDeg;
    }

    public void setBasketLockTarget(double worldAimDeg, double worldAimVelDegPerSec) {
        this.requestedWorldAimDeg = worldAimDeg;
        this.requestedWorldAimVelDegPerSec = worldAimVelDegPerSec;
    }

    public void addTrimDeg(double deltaDeg) {
        this.trimDeg = MathUtil.clamp(this.trimDeg + deltaDeg, -30.0, 30.0);
    }

    public void setTrimDeg(double trimDeg) {
        this.trimDeg = MathUtil.clamp(trimDeg, -30.0, 30.0);
    }

    public double getTrimDeg() {
        return trimDeg;
    }

    /**
     * Converts current raw encoder ticks into mechanical angle (around zero/home, used for soft limits)
     * and robot-relative barrel angle (mechanical + turretMountOffsetDeg).
     */
    private void updateAngleEstimate() {
        TurretRatioModel ratio = cfg.buildTurretRatioModel();
        currentMechAngleDeg = ratio.ticksToDegrees(
                hw.turretMotor.positionTicks, cfg.turretEncoderSign, zeroOffsetTicks, 0.0);
        currentRobotAngleDeg = currentMechAngleDeg + cfg.turretMountOffsetDeg;
        currentRobotVelDegPerSec = ratio.ticksPerSecToDegPerSec(
                hw.turretMotor.velocityTicksPerSec, cfg.turretEncoderSign);
    }

    public void update(double dtSec) {
        updateAngleEstimate();

        if (mode == Mode.DISABLED_COAST) {
            lastCommandVolts = 0.0;
            hw.turretMotor.setPower(0.0);
            lastErrorDeg = 0.0;
            return;
        }

        if (mode == Mode.MANUAL_VOLTS) {
            double v = manualVolts;
            if (!cfg.turretContinuousRotation) {
                if (currentMechAngleDeg >= cfg.turretMaxAngleDeg && v > 0.0) {
                    v = 0.0;
                } else if (currentMechAngleDeg <= cfg.turretMinAngleDeg && v < 0.0) {
                    v = 0.0;
                }
            }
            lastCommandVolts = v;
            hw.turretMotor.setVolts(v, hw.getBatteryVoltage());
            lastErrorDeg = 0.0;
            return;
        }

        // Compute desired barrel robot-relative angle & velocity feedforward
        double rawDesiredBarrelDeg;
        double desiredRobotVelDegPerSec = 0.0;
        double robotOmegaDegPerSec = loc.getOmegaDegPerSec();

        if (mode == Mode.BASKET_LOCK) {
            rawDesiredBarrelDeg = (requestedWorldAimDeg + trimDeg) - loc.getHeadingDeg();
            desiredRobotVelDegPerSec = requestedWorldAimVelDegPerSec - robotOmegaDegPerSec;
        } else if (mode == Mode.FIELD_ANGLE) {
            rawDesiredBarrelDeg = (requestedFieldAngleDeg + trimDeg) - loc.getHeadingDeg();
            desiredRobotVelDegPerSec = -robotOmegaDegPerSec;
        } else {
            rawDesiredBarrelDeg = requestedRobotAngleDeg + trimDeg;
            desiredRobotVelDegPerSec = 0.0;
        }

        // Convert barrel target into mechanical home-relative coordinates before applying soft limits
        double rawDesiredMechDeg = rawDesiredBarrelDeg - cfg.turretMountOffsetDeg;
        double bestMechAngle = selectBestWrappedAngle(rawDesiredMechDeg);
        if (!cfg.turretContinuousRotation) {
            bestMechAngle = MathUtil.clamp(bestMechAngle, cfg.turretMinAngleDeg, cfg.turretMaxAngleDeg);
        }

        // Smooth asymmetric motion profile without mid-range bypass thumps
        AsymmetricMotionProfile.State profState = profile.step(
                bestMechAngle, desiredRobotVelDegPerSec,
                cfg.turretMaxVelDegPerSec, cfg.turretMaxAccelDegPerSecSq, cfg.turretMaxAccelDegPerSecSq,
                dtSec);

        targetMechAngleDeg = profState.position;
        targetRobotAngleDeg = targetMechAngleDeg + cfg.turretMountOffsetDeg;
        targetRobotVelDegPerSec = profState.velocity;

        // Soft-limit velocity clamp on mechanical angle
        if (!cfg.turretContinuousRotation) {
            if ((currentMechAngleDeg >= cfg.turretMaxAngleDeg - 2.0 && targetRobotVelDegPerSec > 0.0)
                    || (currentMechAngleDeg <= cfg.turretMinAngleDeg + 2.0 && targetRobotVelDegPerSec < 0.0)) {
                targetRobotVelDegPerSec = 0.0;
            }
        }

        pidf.setGains(cfg.turretKp, cfg.turretKi, cfg.turretKd, cfg.turretKs, cfg.turretKv, 0.0);
        pidf.setIntegralOptions(cfg.turretIZoneDeg, 2.0, true);

        double volts = pidf.calculate(
                currentMechAngleDeg, currentRobotVelDegPerSec,
                targetMechAngleDeg, targetRobotVelDegPerSec, 0.0, dtSec);
        volts = MathUtil.clamp(volts, -cfg.turretMaxVolts, cfg.turretMaxVolts);

        lastErrorDeg = bestMechAngle - currentMechAngleDeg;
        lastCommandVolts = volts;
        hw.turretMotor.setVolts(volts, hw.getBatteryVoltage());
    }

    /**
     * Evaluates all 360-degree equivalents of rawDesiredMechDeg inside mechanical soft limits,
     * applying hysteresis against targetMechAngleDeg to eliminate seam oscillation.
     */
    private double selectBestWrappedAngle(double rawDesiredMechDeg) {
        double wrapped = MathUtil.wrapDegrees(rawDesiredMechDeg);
        if (cfg.turretContinuousRotation) {
            return currentMechAngleDeg + MathUtil.angleDiffDeg(wrapped, currentMechAngleDeg);
        }

        double bestCandidate = Double.NaN;
        double bestScore = Double.MAX_VALUE;
        for (int k = -2; k <= 2; k++) {
            double candidate = wrapped + 360.0 * k;
            if (candidate >= cfg.turretMinAngleDeg && candidate <= cfg.turretMaxAngleDeg) {
                double distFromCurrent = Math.abs(candidate - currentMechAngleDeg);
                double distFromPrevTarget = Math.abs(candidate - targetMechAngleDeg);
                // Hysteresis bias favors staying near previous target branch unless significantly shorter
                double score = distFromCurrent + 0.35 * Math.min(distFromPrevTarget, cfg.turretWrapHysteresisDeg);
                if (score < bestScore) {
                    bestScore = score;
                    bestCandidate = candidate;
                }
            }
        }
        if (!Double.isNaN(bestCandidate)) {
            return bestCandidate;
        }
        // Fallback: clamp closest wrapped angle into [min, max]
        double nearest = currentMechAngleDeg + MathUtil.angleDiffDeg(wrapped, currentMechAngleDeg);
        return MathUtil.clamp(nearest, cfg.turretMinAngleDeg, cfg.turretMaxAngleDeg);
    }

    public int getRawTicks() {
        return hw.turretMotor.positionTicks;
    }

    public double getZeroOffsetTicks() {
        return zeroOffsetTicks;
    }

    public double getMechanicalAngleDeg() {
        return currentMechAngleDeg;
    }

    public double getCurrentAngleDeg() {
        return currentRobotAngleDeg;
    }

    public double getWorldAngleDeg() {
        return MathUtil.wrapDegrees(loc.getHeadingDeg() + currentRobotAngleDeg);
    }

    public double getWorldAngleRad() {
        return Math.toRadians(getWorldAngleDeg());
    }

    public double getTargetAngleDeg() {
        return targetRobotAngleDeg;
    }

    public double getErrorDeg() {
        return lastErrorDeg;
    }

    public double getAngularVelDegPerSec() {
        return currentRobotVelDegPerSec;
    }

    public double getLastCommandVolts() {
        return lastCommandVolts;
    }

    public boolean isLockedOnTarget() {
        if (mode == Mode.DISABLED_COAST || mode == Mode.MANUAL_VOLTS) {
            return false;
        }
        return Math.abs(lastErrorDeg) <= cfg.turretReadyToleranceDeg;
    }
}
