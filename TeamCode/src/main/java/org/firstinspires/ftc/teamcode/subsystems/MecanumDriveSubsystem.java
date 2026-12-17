package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.math.MathUtil;

/**
 * Field-centric & robot-centric Mecanum drivetrain with independent driver perspective zero,
 * optional automatic heading-hold stabilization, precision slow mode, and closed-loop
 * pose navigation for Autonomous.
 */
public class MecanumDriveSubsystem {

    private final RobotHardware hw;
    private final RobotConfig cfg;
    private final LocalizationSubsystem loc;

    private double driverHeadingZeroRad = 0.0;
    private boolean headingHoldEnabled = false;
    private double heldHeadingRad = 0.0;
    private boolean heldHeadingLatched = false;
    private double manualTurnSettleTimerSec = 0.0;
    private boolean wasRotatingManually = false;

    public MecanumDriveSubsystem(RobotHardware hw, RobotConfig cfg, LocalizationSubsystem loc) {
        this.hw = hw;
        this.cfg = cfg;
        this.loc = loc;
    }

    public void resetDriverHeadingZero() {
        driverHeadingZeroRad = loc.getHeadingRad();
        heldHeadingRad = loc.getHeadingRad();
        heldHeadingLatched = true;
    }

    public void setHeadingHoldEnabled(boolean enabled) {
        this.headingHoldEnabled = enabled;
        if (enabled) {
            heldHeadingRad = loc.getHeadingRad();
            heldHeadingLatched = true;
            manualTurnSettleTimerSec = 0.0;
        }
    }

    public boolean isHeadingHoldEnabled() {
        return headingHoldEnabled;
    }

    /**
     * Drives using joystick inputs where forward > 0 is away from driver,
     * left > 0 is strafe left, and ccw > 0 is turn counter-clockwise.
     */
    public void driveFieldCentric(double forward, double left, double ccw,
                                  boolean fieldRelative, boolean precisionMode) {
        double fwd = MathUtil.deadbandScaled(forward, 0.06);
        double lft = MathUtil.deadbandScaled(left, 0.06);
        double rot = MathUtil.deadbandScaled(ccw, 0.06);

        if (precisionMode) {
            double s = MathUtil.clamp(cfg.slowModeScale, 0.15, 1.0);
            fwd *= s;
            lft *= s;
            rot *= s;
        }

        if (headingHoldEnabled) {
            if (Math.abs(rot) > 0.02) {
                wasRotatingManually = true;
                heldHeadingLatched = false;
                manualTurnSettleTimerSec = 0.12;
            } else {
                if (wasRotatingManually) {
                    manualTurnSettleTimerSec = Math.max(0.0, manualTurnSettleTimerSec - 0.02);
                    if (manualTurnSettleTimerSec <= 0.0 || Math.abs(loc.getOmegaRadPerSec()) < 0.15) {
                        heldHeadingRad = loc.getHeadingRad();
                        heldHeadingLatched = true;
                        wasRotatingManually = false;
                    }
                } else if (!heldHeadingLatched) {
                    heldHeadingRad = loc.getHeadingRad();
                    heldHeadingLatched = true;
                }
                if (heldHeadingLatched) {
                    double errRad = MathUtil.angleDiffRad(heldHeadingRad, loc.getHeadingRad());
                    rot = MathUtil.clamp(
                            cfg.headingHoldKp * errRad - cfg.headingHoldKd * loc.getOmegaRadPerSec(),
                            -0.65, 0.65);
                    if (Math.abs(errRad) < Math.toRadians(1.0) && Math.abs(loc.getOmegaRadPerSec()) < 0.05) {
                        rot = 0.0;
                    }
                }
            }
        }

        if (fieldRelative) {
            double relHeading = loc.getHeadingRad() - driverHeadingZeroRad;
            double cosH = Math.cos(relHeading);
            double sinH = Math.sin(relHeading);
            // Rotate field vector (fwd, lft) by -relHeading into robot frame
            double robotFwd = fwd * cosH + lft * sinH;
            double robotLeft = -fwd * sinH + lft * cosH;
            driveRobotRelative(robotFwd, robotLeft, rot);
        } else {
            driveRobotRelative(fwd, lft, rot);
        }
    }

    /**
     * Standard Mecanum kinematics in robot frame (+X forward, +Y left, +CCW).
     */
    public void driveRobotRelative(double forward, double left, double ccw) {
        double fl = forward - left - ccw;
        double bl = forward + left - ccw;
        double fr = forward + left + ccw;
        double br = forward - left + ccw;

        double maxMag = Math.max(1.0,
                Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                        Math.max(Math.abs(fr), Math.abs(br))));

        hw.frontLeftMotor.setPower(fl / maxMag);
        hw.backLeftMotor.setPower(bl / maxMag);
        hw.frontRightMotor.setPower(fr / maxMag);
        hw.backRightMotor.setPower(br / maxMag);
    }

    /**
     * Simple closed-loop P-controller in field coordinates for Autonomous waypoints.
     *
     * @return true when within posTolM and headingTolDeg.
     */
    public boolean driveToPose(double targetXM, double targetYM, double targetHeadingDeg,
                               double maxSpeed, double posTolM, double headingTolDeg) {
        double dx = targetXM - loc.getXM();
        double dy = targetYM - loc.getYM();
        double dist = Math.hypot(dx, dy);

        double headingErrRad = MathUtil.angleDiffRad(
                Math.toRadians(targetHeadingDeg), loc.getHeadingRad());

        if (dist <= posTolM && Math.abs(Math.toDegrees(headingErrRad)) <= headingTolDeg) {
            stop();
            return true;
        }

        double speedGain = 2.2;
        double vxField = MathUtil.clamp(dx * speedGain, -maxSpeed, maxSpeed);
        double vyField = MathUtil.clamp(dy * speedGain, -maxSpeed, maxSpeed);

        double cosH = Math.cos(loc.getHeadingRad());
        double sinH = Math.sin(loc.getHeadingRad());
        double robotFwd = vxField * cosH + vyField * sinH;
        double robotLeft = -vxField * sinH + vyField * cosH;

        double rot = MathUtil.clamp(
                cfg.headingHoldKp * headingErrRad - cfg.headingHoldKd * loc.getOmegaRadPerSec(),
                -maxSpeed, maxSpeed);

        driveRobotRelative(robotFwd, robotLeft, rot);
        return false;
    }

    /**
     * Drives with field-frame normalized velocity commands and closed-loop heading tracking
     * (used by HolonomicPathFollower).
     */
    public void driveFieldVelocity(double vxFieldCmd, double vyFieldCmd,
                                   double targetHeadingRad, double maxSpeed) {
        double mag = Math.hypot(vxFieldCmd, vyFieldCmd);
        double vx = vxFieldCmd;
        double vy = vyFieldCmd;
        if (mag > maxSpeed && mag > 1e-6) {
            vx = (vxFieldCmd / mag) * maxSpeed;
            vy = (vyFieldCmd / mag) * maxSpeed;
        }

        double cosH = Math.cos(loc.getHeadingRad());
        double sinH = Math.sin(loc.getHeadingRad());
        double robotFwd = vx * cosH + vy * sinH;
        double robotLeft = -vx * sinH + vy * cosH;

        double headingErrRad = MathUtil.angleDiffRad(targetHeadingRad, loc.getHeadingRad());
        double rot = MathUtil.clamp(
                cfg.headingHoldKp * headingErrRad - cfg.headingHoldKd * loc.getOmegaRadPerSec(),
                -Math.max(0.45, maxSpeed), Math.max(0.45, maxSpeed));

        driveRobotRelative(robotFwd, robotLeft, rot);
    }

    public void testSingleWheel(int index, double power) {
        hw.frontLeftMotor.setPower(index == 0 ? power : 0.0);
        hw.frontRightMotor.setPower(index == 1 ? power : 0.0);
        hw.backLeftMotor.setPower(index == 2 ? power : 0.0);
        hw.backRightMotor.setPower(index == 3 ? power : 0.0);
    }

    public void stop() {
        hw.frontLeftMotor.setPower(0.0);
        hw.frontRightMotor.setPower(0.0);
        hw.backLeftMotor.setPower(0.0);
        hw.backRightMotor.setPower(0.0);
    }
}
