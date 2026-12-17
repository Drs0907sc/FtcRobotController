package org.firstinspires.ftc.teamcode.math;

/**
 * Pure-Java math and color-space utilities safe for both Android Control Hub and
 * desktop JVM FTC simulators (no android.graphics dependency).
 */
public final class MathUtil {

    private MathUtil() {
    }

    public static double clamp(double val, double min, double max) {
        if (min > max) {
            double tmp = min;
            min = max;
            max = tmp;
        }
        return Math.max(min, Math.min(max, val));
    }

    public static double deadband(double val, double threshold) {
        return (Math.abs(val) < threshold) ? 0.0 : val;
    }

    public static double deadbandScaled(double val, double threshold) {
        double abs = Math.abs(val);
        if (abs <= threshold) {
            return 0.0;
        }
        double scaled = (abs - threshold) / (1.0 - threshold);
        return Math.copySign(clamp(scaled, 0.0, 1.0), val);
    }

    /**
     * Wraps angle in degrees to [-180.0, 180.0).
     */
    public static double wrapDegrees(double deg) {
        double wrapped = (deg + 180.0) % 360.0;
        if (wrapped < 0.0) {
            wrapped += 360.0;
        }
        return wrapped - 180.0;
    }

    /**
     * Wraps angle in radians to [-PI, PI).
     */
    public static double wrapRadians(double rad) {
        double twoPi = 2.0 * Math.PI;
        double wrapped = (rad + Math.PI) % twoPi;
        if (wrapped < 0.0) {
            wrapped += twoPi;
        }
        return wrapped - Math.PI;
    }

    public static double angleDiffDeg(double targetDeg, double currentDeg) {
        return wrapDegrees(targetDeg - currentDeg);
    }

    public static double angleDiffRad(double targetRad, double currentRad) {
        return wrapRadians(targetRad - currentRad);
    }

    public static double applyKs(double commandVolts, double kS, double deadbandVolts) {
        if (Math.abs(commandVolts) <= deadbandVolts) {
            return 0.0;
        }
        return commandVolts + Math.copySign(kS, commandVolts);
    }

    /**
     * Pure-Java RGB to HSV conversion (zero Android dependencies).
     *
     * @param r      normalized red [0..1]
     * @param g      normalized green [0..1]
     * @param b      normalized blue [0..1]
     * @param hsvOut length >= 3: [0] = Hue [0..360), [1] = Saturation [0..1], [2] = Value [0..1]
     */
    public static void rgbToHsv(float r, float g, float b, float[] hsvOut) {
        if (hsvOut == null || hsvOut.length < 3) {
            return;
        }
        float max = Math.max(r, Math.max(g, b));
        float min = Math.min(r, Math.min(g, b));
        float delta = max - min;

        float hue;
        if (delta <= 1e-6f) {
            hue = 0.0f;
        } else if (max == r) {
            hue = 60.0f * (((g - b) / delta) % 6.0f);
        } else if (max == g) {
            hue = 60.0f * (((b - r) / delta) + 2.0f);
        } else {
            hue = 60.0f * (((r - g) / delta) + 4.0f);
        }
        if (hue < 0.0f) {
            hue += 360.0f;
        }

        float sat = (max <= 1e-6f) ? 0.0f : (delta / max);
        hsvOut[0] = hue;
        hsvOut[1] = sat;
        hsvOut[2] = max;
    }
}
