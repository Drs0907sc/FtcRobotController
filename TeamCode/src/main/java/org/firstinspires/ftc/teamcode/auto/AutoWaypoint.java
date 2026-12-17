package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.math.MathUtil;

/**
 * Holonomic path waypoint supporting both exact stop-and-settle targets and
 * smooth lookahead pass-through corners for continuous curved driving.
 */
public class AutoWaypoint {

    public final double xM;
    public final double yM;
    public final double headingDeg;
    public final double maxSpeed;
    public final boolean passThrough;
    public final double lookaheadM;

    public AutoWaypoint(double xM, double yM, double headingDeg,
                        double maxSpeed, boolean passThrough, double lookaheadM) {
        this.xM = xM;
        this.yM = yM;
        this.headingDeg = MathUtil.wrapDegrees(headingDeg);
        this.maxSpeed = MathUtil.clamp(maxSpeed, 0.15, 1.0);
        this.passThrough = passThrough;
        this.lookaheadM = MathUtil.clamp(lookaheadM, 0.10, 0.80);
    }

    public static AutoWaypoint stopAt(double xM, double yM, double headingDeg, double maxSpeed) {
        return new AutoWaypoint(xM, yM, headingDeg, maxSpeed, false, 0.25);
    }

    public static AutoWaypoint passThrough(double xM, double yM, double headingDeg,
                                           double maxSpeed, double lookaheadM) {
        return new AutoWaypoint(xM, yM, headingDeg, maxSpeed, true, lookaheadM);
    }

    public AutoWaypoint withSpeedScale(double scale) {
        return new AutoWaypoint(xM, yM, headingDeg, maxSpeed * scale, passThrough, lookaheadM);
    }

    /**
     * Mirrors field Y and heading for Red/Blue alliance symmetry.
     */
    public AutoWaypoint mirrorAllianceY() {
        return new AutoWaypoint(xM, -yM, -headingDeg, maxSpeed, passThrough, lookaheadM);
    }
}
