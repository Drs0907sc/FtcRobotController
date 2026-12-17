package org.firstinspires.ftc.teamcode.config;

/**
 * Standard goBILDA 5202/5203/5204 Yellow Jacket Planetary Gear Motor presets.
 * Provides nominal gearbox ratio and encoder counts per output shaft revolution.
 */
public enum GoBildaMotorPreset {
    BARE_6000_RPM("Bare 6000 RPM (1:1)", 1.0, 28.0),
    RPM_1620("1620 RPM (3.7:1)", 3.7, 103.8),
    RPM_1150("1150 RPM (5.2:1)", 5.203, 145.1),
    RPM_435("435 RPM (13.7:1)", 13.7, 384.5),
    RPM_312("312 RPM (19.2:1)", 19.2, 537.7),
    RPM_223("223 RPM (26.9:1)", 26.9, 751.8),
    RPM_117("117 RPM (50.9:1)", 50.9, 1425.1),
    RPM_84("84 RPM (71.2:1)", 71.2, 1993.6),
    RPM_60("60 RPM (99.5:1)", 99.5, 2786.2),
    RPM_43("43 RPM (139.1:1)", 139.1, 3895.9),
    RPM_30("30 RPM (192.0:1)", 192.0, 5377.1),
    CUSTOM("Custom Motor", 1.0, 28.0);

    private final String label;
    private final double gearboxRatio;
    private final double ticksPerOutputRev;

    GoBildaMotorPreset(String label, double gearboxRatio, double ticksPerOutputRev) {
        this.label = label;
        this.gearboxRatio = gearboxRatio;
        this.ticksPerOutputRev = ticksPerOutputRev;
    }

    public String getLabel() {
        return label;
    }

    public double getGearboxRatio() {
        return gearboxRatio;
    }

    public double getTicksPerOutputRev() {
        return ticksPerOutputRev;
    }

    public GoBildaMotorPreset next() {
        GoBildaMotorPreset[] vals = values();
        return vals[(ordinal() + 1) % vals.length];
    }

    public GoBildaMotorPreset prev() {
        GoBildaMotorPreset[] vals = values();
        return vals[(ordinal() - 1 + vals.length) % vals.length];
    }

    public static GoBildaMotorPreset fromNameSafe(String name, GoBildaMotorPreset fallback) {
        if (name == null) {
            return fallback;
        }
        try {
            return GoBildaMotorPreset.valueOf(name.trim());
        } catch (IllegalArgumentException ignored) {
            return fallback;
        }
    }
}
