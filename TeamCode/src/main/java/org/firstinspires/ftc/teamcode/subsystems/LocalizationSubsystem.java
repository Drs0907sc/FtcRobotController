package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.math.BallisticsSolver;
import org.firstinspires.ftc.teamcode.math.MathUtil;

/**
 * Field-frame robot localization & turret-pivot kinematics using goBILDA Pinpoint
 * (with graceful IMU / zero-fallback if Pinpoint is temporarily unavailable).
 * Also provides the 2-Ray Basket Triangulation solver for exact goal discovery.
 */
public class LocalizationSubsystem {

    public static class TriangulationRay {
        public final double originX;
        public final double originY;
        public final double worldAngleRad;

        public TriangulationRay(double originX, double originY, double worldAngleRad) {
            this.originX = originX;
            this.originY = originY;
            this.worldAngleRad = worldAngleRad;
        }
    }

    private final RobotHardware hw;
    private final RobotConfig cfg;

    private double xM = 0.0;
    private double yM = 0.0;
    private double headingRad = 0.0;
    private double unwrappedHeadingRad = 0.0;

    private double vxFieldMps = 0.0;
    private double vyFieldMps = 0.0;
    private double omegaRadPerSec = 0.0;

    private double lastRawHeadingRad = 0.0;
    private double lastXM = 0.0;
    private double lastYM = 0.0;
    private double lastUnwrappedHeadingRad = 0.0;
    private boolean hasLastSample = false;

    private TriangulationRay ray1 = null;
    private String lastTriangulationStatus = "No rays recorded";

    public LocalizationSubsystem(RobotHardware hw, RobotConfig cfg) {
        this.hw = hw;
        this.cfg = cfg;
    }

    public void init(boolean applyPoseReset) {
        if (hw.pinpoint != null) {
            try {
                if (cfg.configurePinpointOnInit) {
                    hw.pinpoint.setOffsets(cfg.pinpointXOffsetMm, cfg.pinpointYOffsetMm, DistanceUnit.MM);
                    hw.pinpoint.setEncoderResolution(cfg.pinpointUseSwingarmPod
                            ? GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD
                            : GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                    hw.pinpoint.setEncoderDirections(
                            cfg.pinpointXReversed
                                    ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                                    : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                            cfg.pinpointYReversed
                                    ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                                    : GoBildaPinpointDriver.EncoderDirection.FORWARD);
                    hw.pinpoint.resetPosAndIMU();
                }
                if (applyPoseReset) {
                    hw.pinpoint.setPosition(new Pose2D(
                            DistanceUnit.METER, cfg.startX_m, cfg.startY_m,
                            AngleUnit.DEGREES, cfg.startHeadingDeg));
                }
            } catch (Throwable ignored) {
            }
        }
        hasLastSample = false;
    }

    public void applyPinpointHardwareConfigNow() {
        if (hw.pinpoint == null) {
            return;
        }
        try {
            hw.pinpoint.setOffsets(cfg.pinpointXOffsetMm, cfg.pinpointYOffsetMm, DistanceUnit.MM);
            hw.pinpoint.setEncoderResolution(cfg.pinpointUseSwingarmPod
                    ? GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD
                    : GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            hw.pinpoint.setEncoderDirections(
                    cfg.pinpointXReversed
                            ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                            : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    cfg.pinpointYReversed
                            ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                            : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        } catch (Throwable ignored) {
        }
    }

    public void setPose(double xM, double yM, double headingDeg) {
        this.xM = xM;
        this.yM = yM;
        this.headingRad = MathUtil.wrapRadians(Math.toRadians(headingDeg));
        this.unwrappedHeadingRad = Math.toRadians(headingDeg);
        this.hasLastSample = false;
        if (hw.pinpoint != null) {
            try {
                hw.pinpoint.setPosition(new Pose2D(
                        DistanceUnit.METER, xM, yM, AngleUnit.DEGREES, headingDeg));
            } catch (Throwable ignored) {
            }
        }
    }

    public void update(double dtSec) {
        double newX = xM;
        double newY = yM;
        double newRawHeading = headingRad;
        double pinpointUnwrapped = Double.NaN;
        double pinpointOmega = Double.NaN;

        if (hw.pinpoint != null) {
            try {
                Pose2D pose = hw.pinpoint.getPosition();
                if (pose != null) {
                    double px = pose.getX(DistanceUnit.METER);
                    double py = pose.getY(DistanceUnit.METER);
                    double ph = pose.getHeading(AngleUnit.RADIANS);
                    if (!Double.isNaN(px) && !Double.isNaN(py) && !Double.isNaN(ph)) {
                        newX = px;
                        newY = py;
                        newRawHeading = MathUtil.wrapRadians(ph);
                    }
                }
                double uh = hw.pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
                if (!Double.isNaN(uh)) {
                    pinpointUnwrapped = uh;
                }
                double hv = hw.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
                if (!Double.isNaN(hv)) {
                    pinpointOmega = hv;
                }
            } catch (Throwable ignored) {
            }
        } else if (hw.imu != null) {
            try {
                newRawHeading = MathUtil.wrapRadians(
                        hw.imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
            } catch (Throwable ignored) {
            }
        }

        this.xM = newX;
        this.yM = newY;
        this.headingRad = newRawHeading;

        if (!Double.isNaN(pinpointUnwrapped)) {
            this.unwrappedHeadingRad = pinpointUnwrapped;
        } else if (!hasLastSample) {
            this.unwrappedHeadingRad = newRawHeading;
        } else {
            double deltaH = MathUtil.angleDiffRad(newRawHeading, lastRawHeadingRad);
            this.unwrappedHeadingRad += deltaH;
        }

        if (hasLastSample && dtSec >= 0.002) {
            double alpha = MathUtil.clamp(cfg.velFilterAlpha, 0.05, 1.0);
            double rawVx = (this.xM - lastXM) / dtSec;
            double rawVy = (this.yM - lastYM) / dtSec;
            // Reject extreme single-frame glitches (> 10 m/s)
            if (Math.abs(rawVx) < 10.0 && Math.abs(rawVy) < 10.0) {
                vxFieldMps = alpha * rawVx + (1.0 - alpha) * vxFieldMps;
                vyFieldMps = alpha * rawVy + (1.0 - alpha) * vyFieldMps;
            }

            if (!Double.isNaN(pinpointOmega) && Math.abs(pinpointOmega) < 35.0) {
                omegaRadPerSec = alpha * pinpointOmega + (1.0 - alpha) * omegaRadPerSec;
            } else {
                double rawOmega = (this.unwrappedHeadingRad - lastUnwrappedHeadingRad) / dtSec;
                if (Math.abs(rawOmega) < 35.0) {
                    omegaRadPerSec = alpha * rawOmega + (1.0 - alpha) * omegaRadPerSec;
                }
            }
        }

        lastXM = this.xM;
        lastYM = this.yM;
        lastRawHeadingRad = newRawHeading;
        lastUnwrappedHeadingRad = this.unwrappedHeadingRad;
        hasLastSample = true;
    }

    public BallisticsSolver.PivotState getTurretPivotState() {
        double cosT = Math.cos(headingRad);
        double sinT = Math.sin(headingRad);
        double fwd = cfg.turretOffsetForwardM;
        double left = cfg.turretOffsetLeftM;

        double pivotX = xM + fwd * cosT - left * sinT;
        double pivotY = yM + fwd * sinT + left * cosT;

        double pivotVx = vxFieldMps - omegaRadPerSec * (fwd * sinT + left * cosT);
        double pivotVy = vyFieldMps + omegaRadPerSec * (fwd * cosT - left * sinT);

        return new BallisticsSolver.PivotState(pivotX, pivotY, pivotVx, pivotVy);
    }

    /**
     * Step 1 of 2-Ray Basket Triangulation: record ray origin (turret pivot) & world angle.
     */
    public void recordTriangulationRay1(double turretWorldAngleRad) {
        BallisticsSolver.PivotState p = getTurretPivotState();
        ray1 = new TriangulationRay(p.xM, p.yM, turretWorldAngleRad);
        lastTriangulationStatus = String.format("Ray1 saved at (%.2f, %.2f)m @ %.1f deg",
                p.xM, p.yM, Math.toDegrees(turretWorldAngleRad));
    }

    /**
     * Step 2 of 2-Ray Basket Triangulation: intersects Ray 1 and Ray 2 to discover exact
     * (basketX_m, basketY_m) in field coordinates and writes them into RobotConfig.
     */
    public boolean recordTriangulationRay2AndSolve(double turretWorldAngleRad) {
        if (ray1 == null) {
            lastTriangulationStatus = "Record Ray 1 first!";
            return false;
        }
        BallisticsSolver.PivotState p2 = getTurretPivotState();
        double phi1 = ray1.worldAngleRad;
        double phi2 = turretWorldAngleRad;

        double c1 = Math.cos(phi1);
        double s1 = Math.sin(phi1);
        double c2 = Math.cos(phi2);
        double s2 = Math.sin(phi2);

        double det = Math.sin(phi1 - phi2);
        if (Math.abs(det) < 0.12) {
            lastTriangulationStatus = "Rays too parallel! Strafe farther sideways (>0.7m).";
            return false;
        }

        double dx = p2.xM - ray1.originX;
        double dy = p2.yM - ray1.originY;

        double t1 = (-s2 * dx + c2 * dy) / det;
        double t2 = (-s1 * dx + c1 * dy) / det;

        if (t1 < 0.2 || t2 < 0.2 || t1 > 12.0 || t2 > 12.0) {
            lastTriangulationStatus = String.format(
                    "Invalid intersection (s1=%.2f, s2=%.2f). Check aim & encoder sign.", t1, t2);
            return false;
        }

        cfg.basketX_m = ray1.originX + t1 * c1;
        cfg.basketY_m = ray1.originY + t1 * s1;
        cfg.storeActiveBasketToAlliance();
        lastTriangulationStatus = String.format("Triangulated Basket: (%.3f, %.3f)m!",
                cfg.basketX_m, cfg.basketY_m);
        return true;
    }

    /**
     * Quick-sets the basket coordinates at a known distance along the turret's current world ray.
     */
    public void setBasketAlongCurrentAim(double turretWorldAngleRad, double distanceM) {
        BallisticsSolver.PivotState p = getTurretPivotState();
        cfg.basketX_m = p.xM + distanceM * Math.cos(turretWorldAngleRad);
        cfg.basketY_m = p.yM + distanceM * Math.sin(turretWorldAngleRad);
        cfg.storeActiveBasketToAlliance();
        lastTriangulationStatus = String.format("Basket set %.2fm ahead -> (%.3f, %.3f)m",
                distanceM, cfg.basketX_m, cfg.basketY_m);
    }

    public double getXM() { return xM; }
    public double getYM() { return yM; }
    public double getHeadingRad() { return headingRad; }
    public double getHeadingDeg() { return Math.toDegrees(headingRad); }
    public double getUnwrappedHeadingDeg() { return Math.toDegrees(unwrappedHeadingRad); }
    public double getVxFieldMps() { return vxFieldMps; }
    public double getVyFieldMps() { return vyFieldMps; }
    public double getOmegaRadPerSec() { return omegaRadPerSec; }
    public double getOmegaDegPerSec() { return Math.toDegrees(omegaRadPerSec); }
    public String getLastTriangulationStatus() { return lastTriangulationStatus; }
    public boolean hasRay1() { return ray1 != null; }

    public String getPinpointStatusString() {
        if (hw.pinpoint == null) {
            return "MISSING";
        }
        try {
            return hw.pinpoint.getDeviceStatus().name()
                    + " (" + hw.pinpoint.getLoopTime() + "us)";
        } catch (Throwable t) {
            return "OK";
        }
    }
}
