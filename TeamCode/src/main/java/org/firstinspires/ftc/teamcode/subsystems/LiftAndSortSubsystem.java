package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.math.ExtendedPIDFController;
import org.firstinspires.ftc.teamcode.math.MathUtil;

/**
 * Lift, Analog Lift Encoder, Release Servo, and Sorting Gate Servo (0.65 simulator threshold).
 * Enforces [0.0 mm, 600.0 mm] soft limits inside the 610 mm physical hard stop and uses
 * constant kG gravity feedforward for the 0.6 kg angled lift carriage.
 */
public class LiftAndSortSubsystem {

    public enum PresetHeight {
        DOWN_MM(0.0),
        LOW_MM(200.0),
        MID_MM(400.0),
        HIGH_MM(585.0);

        public final double heightMm;

        PresetHeight(double heightMm) {
            this.heightMm = heightMm;
        }

        public PresetHeight next() {
            PresetHeight[] vals = values();
            return vals[(ordinal() + 1) % vals.length];
        }
    }

    public enum GateMode {
        ROUTE_SHOOTER,
        ROUTE_LIFT,
        AUTO_COLOR_SORT
    }

    private final RobotHardware hw;
    private final RobotConfig cfg;
    private final ExtendedPIDFController liftPid;

    private boolean manualMode = false;
    private double manualVolts = 0.0;
    private double targetHeightMm = 0.0;
    private double zeroOffsetTicks = 0.0;
    private double currentMotorHeightMm = 0.0;
    private double currentMotorVelMmPerSec = 0.0;
    private double analogVoltage = 0.0;
    private double analogHeightMm = 0.0;

    private GateMode gateMode = GateMode.ROUTE_SHOOTER;
    private boolean gateToShooterActive = true;
    private boolean releaseOpen = false;
    private PresetHeight currentPreset = PresetHeight.DOWN_MM;

    public LiftAndSortSubsystem(RobotHardware hw, RobotConfig cfg) {
        this.hw = hw;
        this.cfg = cfg;
        this.liftPid = new ExtendedPIDFController(cfg.liftKp, 0.0, cfg.liftKd, 0.0, 0.0, 0.0);
    }

    public void init() {
        zeroOffsetTicks = hw.liftMotor.positionTicks;
        targetHeightMm = 0.0;
        manualMode = false;
        gateMode = GateMode.ROUTE_SHOOTER;
        gateToShooterActive = true;
        releaseOpen = false;
        applyServos();
    }

    public void zeroLiftAtBottom() {
        zeroOffsetTicks = hw.liftMotor.positionTicks;
        targetHeightMm = 0.0;
        liftPid.reset();
    }

    public void setTargetHeightMm(double heightMm) {
        this.manualMode = false;
        this.targetHeightMm = MathUtil.clamp(heightMm, cfg.liftMinMm, cfg.liftMaxMm);
    }

    public void setManualJogPower(double power) {
        setManualJogVolts(power * 12.0);
    }

    public void setManualJogVolts(double jogVolts) {
        this.manualMode = true;
        this.manualVolts = MathUtil.clamp(jogVolts, -cfg.liftMaxVolts, cfg.liftMaxVolts);
    }

    public void holdCurrentHeight() {
        if (manualMode) {
            manualMode = false;
            targetHeightMm = MathUtil.clamp(getHeightMm(), cfg.liftMinMm, cfg.liftMaxMm);
            liftPid.reset();
        }
    }

    public void cycleNextPreset() {
        currentPreset = currentPreset.next();
        setTargetHeightMm(currentPreset.heightMm);
    }

    public void setPreset(PresetHeight preset) {
        currentPreset = preset;
        setTargetHeightMm(preset.heightMm);
    }

    public void setGateMode(GateMode gateMode) {
        this.gateMode = gateMode;
    }

    public GateMode getGateMode() {
        return gateMode;
    }

    public void routeToShooter() {
        gateMode = GateMode.ROUTE_SHOOTER;
        gateToShooterActive = true;
    }

    public void routeToLift() {
        gateMode = GateMode.ROUTE_LIFT;
        gateToShooterActive = false;
    }

    public void toggleRelease() {
        releaseOpen = !releaseOpen;
    }

    public void setReleaseOpen(boolean open) {
        this.releaseOpen = open;
    }

    public boolean isReleaseOpen() {
        return releaseOpen;
    }

    /**
     * Calibrates motor ticks/mm against the current analog height reading (when near top).
     */
    public boolean calibrateTicksPerMmFromKnownHeight(double knownHeightMm) {
        double deltaTicks = hw.liftMotor.positionTicks - zeroOffsetTicks;
        if (Math.abs(deltaTicks) < 50.0 || knownHeightMm < 50.0) {
            return false;
        }
        cfg.liftTicksPerMm = Math.abs(deltaTicks) / knownHeightMm;
        return true;
    }

    public void update(double dtSec, IntakeAndFeederSubsystem.BallColor detectedColor,
                       IntakeAndFeederSubsystem.BallColor shooterTargetColor,
                       boolean forceRouteShooter) {
        double tpm = Math.max(0.05, cfg.liftTicksPerMm);
        currentMotorHeightMm = (hw.liftMotor.positionTicks - zeroOffsetTicks) / tpm;
        currentMotorVelMmPerSec = hw.liftMotor.velocityTicksPerSec / tpm;

        if (hw.liftAnalogEncoder != null) {
            try {
                analogVoltage = hw.liftAnalogEncoder.getVoltage();
                double spanV = Math.max(0.1, cfg.liftAnalogMaxV - cfg.liftAnalogMinV);
                double ratio = MathUtil.clamp((analogVoltage - cfg.liftAnalogMinV) / spanV, 0.0, 1.0);
                analogHeightMm = ratio * cfg.liftMaxMm;
            } catch (Throwable ignored) {
            }
        }

        double feedbackHeightMm = (cfg.useAnalogLiftEncoder && hw.liftAnalogEncoder != null)
                ? analogHeightMm : currentMotorHeightMm;

        if (manualMode) {
            double v = manualVolts + cfg.liftKg;
            if ((feedbackHeightMm >= cfg.liftMaxMm && manualVolts > 0.0)
                    || (feedbackHeightMm <= cfg.liftMinMm && manualVolts < 0.0)) {
                v = (feedbackHeightMm <= cfg.liftMinMm) ? 0.0 : cfg.liftKg;
            }
            hw.liftMotor.setVolts(MathUtil.clamp(v, -cfg.liftMaxVolts, cfg.liftMaxVolts), hw.getBatteryVoltage());
            targetHeightMm = MathUtil.clamp(feedbackHeightMm, cfg.liftMinMm, cfg.liftMaxMm);
        } else {
            double clampedTarget = MathUtil.clamp(targetHeightMm, cfg.liftMinMm, cfg.liftMaxMm);
            if (clampedTarget <= 5.0 && feedbackHeightMm <= 8.0) {
                hw.liftMotor.setPower(0.0);
            } else {
                liftPid.setGains(cfg.liftKp, 0.0, cfg.liftKd, 0.0, 0.0, 0.0);
                double pidVolts = liftPid.calculate(
                        feedbackHeightMm, currentMotorVelMmPerSec,
                        clampedTarget, 0.0, 0.0, dtSec);
                double totalVolts = MathUtil.clamp(pidVolts + cfg.liftKg, -cfg.liftMaxVolts, cfg.liftMaxVolts);
                hw.liftMotor.setVolts(totalVolts, hw.getBatteryVoltage());
            }
        }

        // Temporary shooter routing override preserves the user's selected GateMode
        if (forceRouteShooter) {
            gateToShooterActive = true;
        } else if (gateMode == GateMode.ROUTE_SHOOTER) {
            gateToShooterActive = true;
        } else if (gateMode == GateMode.ROUTE_LIFT) {
            gateToShooterActive = false;
        } else if (gateMode == GateMode.AUTO_COLOR_SORT) {
            if (detectedColor != IntakeAndFeederSubsystem.BallColor.NONE) {
                gateToShooterActive = (detectedColor == shooterTargetColor);
            }
        }

        applyServos();
    }

    private void applyServos() {
        if (hw.gateServo != null) {
            try {
                double pos = gateToShooterActive ? cfg.getGateShooterPos() : cfg.getGateLiftPos();
                hw.gateServo.setPosition(MathUtil.clamp(pos, 0.0, 1.0));
            } catch (Throwable ignored) {
            }
        }
        if (hw.releaseServo != null) {
            try {
                double pos = releaseOpen ? cfg.releaseOpenPos : cfg.releaseClosedPos;
                hw.releaseServo.setPosition(MathUtil.clamp(pos, 0.0, 1.0));
            } catch (Throwable ignored) {
            }
        }
    }

    public double getHeightMm() {
        return (cfg.useAnalogLiftEncoder && hw.liftAnalogEncoder != null)
                ? analogHeightMm : currentMotorHeightMm;
    }

    public double getMotorHeightMm() { return currentMotorHeightMm; }
    public double getAnalogVoltage() { return analogVoltage; }
    public double getAnalogHeightMm() { return analogHeightMm; }
    public double getTargetHeightMm() { return targetHeightMm; }
    public boolean isGateToShooterActive() { return gateToShooterActive; }
    public PresetHeight getCurrentPreset() { return currentPreset; }
}
