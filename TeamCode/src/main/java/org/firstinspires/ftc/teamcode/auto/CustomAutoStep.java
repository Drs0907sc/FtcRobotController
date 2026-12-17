package org.firstinspires.ftc.teamcode.auto;

import java.util.Locale;

/**
 * Serializable custom autonomous step recorded on the field or edited in CustomAutoBuilderOpMode.
 */
public class CustomAutoStep {

    public enum StepType {
        DRIVE_STOP("Drive & Stop"),
        CURVE_PASS_THROUGH("Curve PassThrough"),
        DRIVE_AND_INTAKE("Drive + Intake"),
        SHOOT_BURST("Shoot Burst"),
        SHOOT_ON_THE_MOVE_TO("Shoot-On-Move To"),
        LIFT_SCORE_RELEASE("Lift + Release"),
        SET_GATE_SHOOTER("Gate -> Shooter"),
        SET_GATE_LIFT("Gate -> Lift"),
        SET_GATE_AUTO_COLOR("Gate -> ColorSort"),
        WAIT_SECONDS("Wait (sec)");

        public final String label;

        StepType(String label) {
            this.label = label;
        }

        public StepType next() {
            StepType[] vals = values();
            return vals[(ordinal() + 1) % vals.length];
        }

        public StepType prev() {
            StepType[] vals = values();
            return vals[(ordinal() - 1 + vals.length) % vals.length];
        }

        public boolean usesPose() {
            return this == DRIVE_STOP || this == CURVE_PASS_THROUGH
                    || this == DRIVE_AND_INTAKE || this == SHOOT_ON_THE_MOVE_TO;
        }

        public static StepType fromNameSafe(String name, StepType fallback) {
            if (name == null) {
                return fallback;
            }
            try {
                return StepType.valueOf(name.trim());
            } catch (IllegalArgumentException ignored) {
                return fallback;
            }
        }
    }

    public StepType type;
    public double xM;
    public double yM;
    public double headingDeg;
    public double speed;
    public double paramSec;
    public double liftMm;

    public CustomAutoStep(StepType type, double xM, double yM, double headingDeg,
                          double speed, double paramSec, double liftMm) {
        this.type = type;
        this.xM = xM;
        this.yM = yM;
        this.headingDeg = headingDeg;
        this.speed = speed;
        this.paramSec = paramSec;
        this.liftMm = liftMm;
    }

    public CustomAutoStep copy() {
        return new CustomAutoStep(type, xM, yM, headingDeg, speed, paramSec, liftMm);
    }

    public String toSummaryString(int index) {
        switch (type) {
            case SHOOT_BURST:
                return String.format(Locale.US, "%d. %s (%.1fs)", index, type.label, paramSec);
            case WAIT_SECONDS:
                return String.format(Locale.US, "%d. %s (%.2fs)", index, type.label, paramSec);
            case LIFT_SCORE_RELEASE:
                return String.format(Locale.US, "%d. %s (%.0fmm, rel %.1fs)", index, type.label, liftMm, paramSec);
            case SET_GATE_SHOOTER:
            case SET_GATE_LIFT:
            case SET_GATE_AUTO_COLOR:
                return String.format(Locale.US, "%d. %s", index, type.label);
            default:
                return String.format(Locale.US, "%d. %s -> (%.2f, %.2f)m @ %.0f deg [spd=%.2f]",
                        index, type.label, xM, yM, headingDeg, speed);
        }
    }
}
