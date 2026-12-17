package org.firstinspires.ftc.teamcode.math;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.List;

/**
 * Computes turret world-aim angle, line-of-sight angular velocity (for feedforward),
 * Shoot-On-The-Move (SOTM) virtual target lead, and smooth PCHIP-interpolated
 * flywheel velocity and hood position from RobotConfig.shotTable.
 */
public class BallisticsSolver {

    public static class PivotState {
        public final double xM;
        public final double yM;
        public final double vxMps;
        public final double vyMps;

        public PivotState(double xM, double yM, double vxMps, double vyMps) {
            this.xM = xM;
            this.yM = yM;
            this.vxMps = vxMps;
            this.vyMps = vyMps;
        }
    }

    public static class AimSolution {
        public double rawDistanceM;
        public double effectiveDistanceM;
        public double worldAimAngleRad;
        public double worldAimAngleDeg;
        public double worldAimAngularVelDegPerSec;
        public double flywheelTicksPerSec;
        public double hoodPos;
        public double timeOfFlightSec;
    }

    private MonotoneCubicSpline flywheelSpline;
    private MonotoneCubicSpline hoodSpline;
    private MonotoneCubicSpline tofSpline;
    private int lastTableHash = 0;

    public void rebuildSplinesIfNeeded(RobotConfig cfg) {
        if (cfg == null) {
            return;
        }
        int hash = computeTableHash(cfg.shotTable);
        if (flywheelSpline == null || hash != lastTableHash) {
            rebuildSplines(cfg);
            lastTableHash = hash;
        }
    }

    public void rebuildSplines(RobotConfig cfg) {
        cfg.sortShotTable();
        List<RobotConfig.ShotPoint> pts = cfg.shotTable;
        if (pts.isEmpty()) {
            cfg.resetShotTableToDefaults();
        }
        int n = pts.size();
        double[] d = new double[n];
        double[] fw = new double[n];
        double[] hd = new double[n];
        double[] tof = new double[n];

        for (int i = 0; i < n; i++) {
            RobotConfig.ShotPoint sp = pts.get(i);
            d[i] = (i > 0 && sp.distanceM <= d[i - 1]) ? (d[i - 1] + 0.01) : sp.distanceM;
            fw[i] = sp.flywheelTicksPerSec;
            hd[i] = sp.hoodPos;
            tof[i] = sp.timeOfFlightSec;
        }

        flywheelSpline = new MonotoneCubicSpline(d, fw);
        hoodSpline = new MonotoneCubicSpline(d, hd);
        tofSpline = new MonotoneCubicSpline(d, tof);
        lastTableHash = computeTableHash(pts);
    }

    public AimSolution solveAimingAndShot(PivotState pivot, double goalX, double goalY, RobotConfig cfg) {
        rebuildSplinesIfNeeded(cfg);

        double staticDx = goalX - pivot.xM;
        double staticDy = goalY - pivot.yM;
        double staticDist = Math.hypot(staticDx, staticDy);

        double leadDx = staticDx;
        double leadDy = staticDy;
        double effectiveDist = staticDist;
        double tof = tofSpline.evaluate(staticDist);

        if (cfg.shootOnTheMoveEnabled) {
            for (int iter = 0; iter < 3; iter++) {
                double totalTime = Math.max(0.0, tof + cfg.shotLatencyCompSec);
                leadDx = staticDx - pivot.vxMps * totalTime;
                leadDy = staticDy - pivot.vyMps * totalTime;
                effectiveDist = Math.hypot(leadDx, leadDy);
                tof = tofSpline.evaluate(effectiveDist);
            }
        }

        double aimAngleRad = Math.atan2(leadDy, leadDx);
        double distSq = Math.max(0.04, leadDx * leadDx + leadDy * leadDy);
        // Line-of-sight angular velocity in world frame: d/dt(atan2(dy, dx)) = (dx*(-vy) - dy*(-vx)) / r^2
        double worldOmegaRadPerSec = (leadDy * pivot.vxMps - leadDx * pivot.vyMps) / distSq;

        AimSolution sol = new AimSolution();
        sol.rawDistanceM = staticDist;
        sol.effectiveDistanceM = effectiveDist;
        sol.worldAimAngleRad = aimAngleRad;
        sol.worldAimAngleDeg = Math.toDegrees(aimAngleRad);
        sol.worldAimAngularVelDegPerSec = Math.toDegrees(worldOmegaRadPerSec);
        sol.flywheelTicksPerSec = MathUtil.clamp(
                flywheelSpline.evaluate(effectiveDist), 0.0, cfg.flywheelMaxTicksPerSec);
        sol.hoodPos = MathUtil.clamp(
                hoodSpline.evaluate(effectiveDist), cfg.hoodMinPos, cfg.hoodMaxPos);
        sol.timeOfFlightSec = tof;
        return sol;
    }

    /**
     * Physics-based projectile kinematics seed for estimating Time-of-Flight (ToF) and
     * initial shot settings from distance, launch height, basket height, and 50 mm flywheel radius.
     */
    public static RobotConfig.ShotPoint computePhysicsSeed(double distanceM, double hoodPos, RobotConfig cfg) {
        double g = 9.81;
        double d = Math.max(0.35, distanceM);
        double dh = cfg.basketZ_m - cfg.shooterLaunchHeightM;
        double clampedHood = MathUtil.clamp(hoodPos, cfg.hoodMinPos, cfg.hoodMaxPos);

        double elevDeg = cfg.hoodAtZeroAngleDeg + clampedHood * (cfg.hoodAtOneAngleDeg - cfg.hoodAtZeroAngleDeg);
        double elevRad = Math.toRadians(MathUtil.clamp(elevDeg, 15.0, 80.0));

        double cosTheta = Math.cos(elevRad);
        double tanTheta = Math.tan(elevRad);
        double denom = 2.0 * cosTheta * cosTheta * Math.max(0.15, d * tanTheta - dh);
        double vLaunch = Math.sqrt((g * d * d) / denom);
        double tof = d / Math.max(0.5, vLaunch * cosTheta);

        double surfaceSpeedMps = vLaunch / Math.max(0.25, cfg.flywheelTransferEfficiency);
        double wheelRevPerSec = surfaceSpeedMps / (2.0 * Math.PI * Math.max(0.01, cfg.flywheelRadiusM));
        double ticksPerSec = MathUtil.clamp(wheelRevPerSec * cfg.flywheelTicksPerRev,
                400.0, cfg.flywheelMaxTicksPerSec);

        return new RobotConfig.ShotPoint(d, ticksPerSec, clampedHood, MathUtil.clamp(tof, 0.15, 2.5));
    }

    public static double estimateTimeOfFlight(double distanceM, double hoodPos, RobotConfig cfg) {
        return computePhysicsSeed(distanceM, hoodPos, cfg).timeOfFlightSec;
    }

    private static int computeTableHash(List<RobotConfig.ShotPoint> pts) {
        int h = pts.size();
        for (RobotConfig.ShotPoint sp : pts) {
            long bits = Double.doubleToLongBits(sp.distanceM)
                    ^ (Double.doubleToLongBits(sp.flywheelTicksPerSec) * 31L)
                    ^ (Double.doubleToLongBits(sp.hoodPos) * 131L)
                    ^ (Double.doubleToLongBits(sp.timeOfFlightSec) * 997L);
            h = 31 * h + (int) (bits ^ (bits >>> 32));
        }
        return h;
    }
}
