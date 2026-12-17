package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.math.MathUtil;
import org.firstinspires.ftc.teamcode.subsystems.RobotSuperstructure;

import java.util.ArrayList;
import java.util.List;

/**
 * Smooth Holonomic Pure-Pursuit / Lookahead Path Follower for Mecanum drivetrains.
 * Cruises through passThrough waypoints without stopping and brakes smoothly to exact
 * pose tolerance at the final stopAt waypoint.
 */
public class HolonomicPathFollower {

    private final List<AutoWaypoint> waypoints = new ArrayList<AutoWaypoint>();
    private final List<AutoWaypoint> fullPolyline = new ArrayList<AutoWaypoint>();

    private int segIdx = 0;
    private double posTolM = 0.045;
    private double headingTolDeg = 2.5;
    private boolean finished = false;

    public HolonomicPathFollower(List<AutoWaypoint> waypoints, double posTolM, double headingTolDeg) {
        if (waypoints != null) {
            this.waypoints.addAll(waypoints);
        }
        this.posTolM = Math.max(0.015, posTolM);
        this.headingTolDeg = Math.max(0.5, headingTolDeg);
    }

    public void start(RobotSuperstructure robot) {
        fullPolyline.clear();
        fullPolyline.add(AutoWaypoint.passThrough(
                robot.localization.getXM(),
                robot.localization.getYM(),
                robot.localization.getHeadingDeg(),
                waypoints.isEmpty() ? 0.6 : waypoints.get(0).maxSpeed,
                0.25));
        fullPolyline.addAll(waypoints);
        segIdx = 0;
        finished = waypoints.isEmpty();
    }

    public boolean update(RobotSuperstructure robot) {
        if (finished || fullPolyline.size() < 2) {
            robot.drive.stop();
            return true;
        }

        double rx = robot.localization.getXM();
        double ry = robot.localization.getYM();
        double rHeadingDeg = robot.localization.getHeadingDeg();

        // Advance segment when projection passes segment end or enters passThrough lookahead
        while (segIdx < fullPolyline.size() - 2) {
            AutoWaypoint a = fullPolyline.get(segIdx);
            AutoWaypoint b = fullPolyline.get(segIdx + 1);
            double abx = b.xM - a.xM;
            double aby = b.yM - a.yM;
            double abLenSq = abx * abx + aby * aby;
            double tProj = (abLenSq < 1e-6) ? 1.0 : ((rx - a.xM) * abx + (ry - a.yM) * aby) / abLenSq;
            double distToB = Math.hypot(b.xM - rx, b.yM - ry);

            if (tProj >= 0.96 || (b.passThrough && distToB <= b.lookaheadM)) {
                segIdx++;
            } else {
                break;
            }
        }

        AutoWaypoint segStart = fullPolyline.get(segIdx);
        AutoWaypoint segEnd = fullPolyline.get(segIdx + 1);
        AutoWaypoint finalGoal = fullPolyline.get(fullPolyline.size() - 1);

        double distToFinal = Math.hypot(finalGoal.xM - rx, finalGoal.yM - ry);
        double headingErrDeg = MathUtil.angleDiffDeg(finalGoal.headingDeg, rHeadingDeg);
        double transSpeed = Math.hypot(robot.localization.getVxFieldMps(), robot.localization.getVyFieldMps());

        if (segIdx >= fullPolyline.size() - 2
                && distToFinal <= posTolM
                && Math.abs(headingErrDeg) <= headingTolDeg
                && transSpeed < 0.14) {
            robot.drive.stop();
            finished = true;
            return true;
        }

        // Compute projection onto active segment
        double sx = segEnd.xM - segStart.xM;
        double sy = segEnd.yM - segStart.yM;
        double sLen = Math.hypot(sx, sy);
        double tProj = 1.0;
        if (sLen > 1e-4) {
            tProj = MathUtil.clamp(((rx - segStart.xM) * sx + (ry - segStart.yM) * sy) / (sLen * sLen), 0.0, 1.0);
        }
        double projX = segStart.xM + tProj * sx;
        double projY = segStart.yM + tProj * sy;

        // Walk forward along polyline by lookaheadM from projection
        double lookahead = segEnd.lookaheadM;
        double targetX = finalGoal.xM;
        double targetY = finalGoal.yM;
        double remainingLookahead = lookahead;

        double curX = projX;
        double curY = projY;
        for (int i = segIdx; i < fullPolyline.size() - 1; i++) {
            AutoWaypoint nextWp = fullPolyline.get(i + 1);
            double dx = nextWp.xM - curX;
            double dy = nextWp.yM - curY;
            double d = Math.hypot(dx, dy);
            if (d >= remainingLookahead && d > 1e-4) {
                double frac = remainingLookahead / d;
                targetX = curX + frac * dx;
                targetY = curY + frac * dy;
                break;
            }
            remainingLookahead -= d;
            curX = nextWp.xM;
            curY = nextWp.yM;
        }

        // When close to the final endpoint, aim directly at finalGoal for tight settling
        if (segIdx >= fullPolyline.size() - 2 && distToFinal <= lookahead) {
            targetX = finalGoal.xM;
            targetY = finalGoal.yM;
        }

        double dirX = targetX - rx;
        double dirY = targetY - ry;
        double dirLen = Math.hypot(dirX, dirY);

        double speedLimit = segEnd.maxSpeed;
        double cmdSpeed;
        boolean approachingFinalStop = (segIdx >= fullPolyline.size() - 2) && !finalGoal.passThrough;
        if (approachingFinalStop) {
            double kPos = 2.6;
            double decelLimit = Math.sqrt(2.0 * 1.45 * distToFinal);
            cmdSpeed = Math.min(speedLimit, Math.max(kPos * distToFinal, decelLimit));
            if (distToFinal < posTolM * 0.45) {
                cmdSpeed = 0.0;
            } else {
                cmdSpeed = Math.max(cmdSpeed, 0.14);
            }
            cmdSpeed = Math.min(cmdSpeed, speedLimit);
        } else {
            cmdSpeed = speedLimit;
        }

        double vxCmd = (dirLen > 1e-4) ? (dirX / dirLen) * cmdSpeed : 0.0;
        double vyCmd = (dirLen > 1e-4) ? (dirY / dirLen) * cmdSpeed : 0.0;

        // Smooth heading interpolation across segment
        double segHeadingDelta = MathUtil.angleDiffDeg(segEnd.headingDeg, segStart.headingDeg);
        double desiredHeadingDeg = (segIdx >= fullPolyline.size() - 2 && distToFinal < 0.35)
                ? finalGoal.headingDeg
                : MathUtil.wrapDegrees(segStart.headingDeg + tProj * segHeadingDelta);

        robot.drive.driveFieldVelocity(vxCmd, vyCmd, Math.toRadians(desiredHeadingDeg), speedLimit);
        return false;
    }

    public int getCurrentSegmentIndex() {
        return segIdx;
    }

    public int getTotalSegments() {
        return Math.max(0, fullPolyline.size() - 1);
    }
}
