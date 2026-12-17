package org.firstinspires.ftc.teamcode.config;

/**
 * Modular representation of the turret's total gear reduction and encoder mapping.
 * Supports three interchangeable modes so an unknown turret ratio can be configured
 * analytically or calibrated empirically at runtime:
 * 1) Preset + External Ratio (e.g. 312 RPM motor * 3.0:1 external gears)
 * 2) Direct Ticks Per Turret Revolution
 * 3) Direct Ticks Per Degree (calibrated by TurretRatioAndLockTuner)
 */
public class TurretRatioModel {

    public enum RatioMode {
        PRESET_PLUS_EXTERNAL,
        DIRECT_TICKS_PER_REV,
        DIRECT_TICKS_PER_DEGREE
    }

    private RatioMode mode = RatioMode.PRESET_PLUS_EXTERNAL;
    private GoBildaMotorPreset motorPreset = GoBildaMotorPreset.RPM_312;
    private double externalRatio = 3.0;
    private double directTicksPerRev = 537.7 * 3.0;
    private double directTicksPerDegree = (537.7 * 3.0) / 360.0;

    public TurretRatioModel() {
    }

    public TurretRatioModel(GoBildaMotorPreset preset, double externalRatio) {
        setPresetAndExternalRatio(preset, externalRatio);
    }

    /**
     * Multiplies driven/driving ratios for multi-stage gear or belt reductions.
     * Example: computeStageProduct(90.0 / 30.0, 48.0 / 24.0) == 6.0.
     */
    public static double computeStageProduct(double... drivenOverDrivingStages) {
        double product = 1.0;
        if (drivenOverDrivingStages != null) {
            for (double stage : drivenOverDrivingStages) {
                if (stage > 0.0 && !Double.isNaN(stage) && !Double.isInfinite(stage)) {
                    product *= stage;
                }
            }
        }
        return product;
    }

    public void setPresetAndExternalRatio(GoBildaMotorPreset preset, double externalRatio) {
        this.mode = RatioMode.PRESET_PLUS_EXTERNAL;
        this.motorPreset = (preset != null) ? preset : GoBildaMotorPreset.RPM_312;
        this.externalRatio = Math.max(0.01, externalRatio);
        this.directTicksPerRev = this.motorPreset.getTicksPerOutputRev() * this.externalRatio;
        this.directTicksPerDegree = this.directTicksPerRev / 360.0;
    }

    public void setDirectTicksPerRev(double ticksPerRev) {
        this.mode = RatioMode.DIRECT_TICKS_PER_REV;
        this.directTicksPerRev = Math.max(1.0, ticksPerRev);
        this.directTicksPerDegree = this.directTicksPerRev / 360.0;
        if (motorPreset != null && motorPreset.getTicksPerOutputRev() > 0.0) {
            this.externalRatio = this.directTicksPerRev / motorPreset.getTicksPerOutputRev();
        }
    }

    public void setDirectTicksPerDegree(double ticksPerDegree) {
        this.mode = RatioMode.DIRECT_TICKS_PER_DEGREE;
        this.directTicksPerDegree = Math.max(0.01, ticksPerDegree);
        this.directTicksPerRev = this.directTicksPerDegree * 360.0;
        if (motorPreset != null && motorPreset.getTicksPerOutputRev() > 0.0) {
            this.externalRatio = this.directTicksPerRev / motorPreset.getTicksPerOutputRev();
        }
    }

    public RatioMode getMode() {
        return mode;
    }

    public void setMode(RatioMode mode) {
        if (mode != null) {
            this.mode = mode;
        }
    }

    public GoBildaMotorPreset getMotorPreset() {
        return motorPreset;
    }

    public void setMotorPreset(GoBildaMotorPreset motorPreset) {
        if (motorPreset != null) {
            this.motorPreset = motorPreset;
        }
    }

    public double getExternalRatio() {
        return externalRatio;
    }

    public void setExternalRatio(double externalRatio) {
        this.externalRatio = Math.max(0.01, externalRatio);
    }

    public double getDirectTicksPerRev() {
        return directTicksPerRev;
    }

    public double getDirectTicksPerDegree() {
        return directTicksPerDegree;
    }

    /**
     * Effective ticks per degree according to the active ratio mode.
     */
    public double getEffectiveTicksPerDegree() {
        switch (mode) {
            case DIRECT_TICKS_PER_DEGREE:
                return Math.max(0.01, directTicksPerDegree);
            case DIRECT_TICKS_PER_REV:
                return Math.max(0.01, directTicksPerRev / 360.0);
            case PRESET_PLUS_EXTERNAL:
            default:
                double baseTicks = (motorPreset != null) ? motorPreset.getTicksPerOutputRev() : 537.7;
                return Math.max(0.01, (baseTicks * Math.max(0.01, externalRatio)) / 360.0);
        }
    }

    public double getEffectiveTicksPerRevolution() {
        return getEffectiveTicksPerDegree() * 360.0;
    }

    public double getImpliedExternalRatio(GoBildaMotorPreset preset) {
        double base = (preset != null) ? preset.getTicksPerOutputRev() : 537.7;
        return getEffectiveTicksPerRevolution() / Math.max(1e-6, base);
    }

    public double ticksToDegrees(double ticks, int encoderSign, double zeroOffsetTicks, double mountOffsetDeg) {
        double tpd = getEffectiveTicksPerDegree();
        int sign = (encoderSign >= 0) ? 1 : -1;
        return mountOffsetDeg + ((ticks - zeroOffsetTicks) * sign) / tpd;
    }

    public double ticksPerSecToDegPerSec(double ticksPerSec, int encoderSign) {
        double tpd = getEffectiveTicksPerDegree();
        int sign = (encoderSign >= 0) ? 1 : -1;
        return (ticksPerSec * sign) / tpd;
    }

    public double degreesToTicks(double targetDeg, int encoderSign, double zeroOffsetTicks, double mountOffsetDeg) {
        double tpd = getEffectiveTicksPerDegree();
        int sign = (encoderSign >= 0) ? 1 : -1;
        return zeroOffsetTicks + ((targetDeg - mountOffsetDeg) * tpd) * sign;
    }

    public static RatioMode modeFromNameSafe(String name, RatioMode fallback) {
        if (name == null) {
            return fallback;
        }
        try {
            return RatioMode.valueOf(name.trim());
        } catch (IllegalArgumentException ignored) {
            return fallback;
        }
    }
}
