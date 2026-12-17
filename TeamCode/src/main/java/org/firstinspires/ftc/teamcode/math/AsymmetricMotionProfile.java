package org.firstinspires.ftc.teamcode.math;

/**
 * Real-time asymmetric trapezoidal velocity & acceleration limiter for smooth
 * tracking of moving setpoints without exciting structural oscillation on
 * high-inertia mechanisms (such as a 0.012 kg*m^2 turret or 0.6 kg lift carriage).
 */
public class AsymmetricMotionProfile {

    public static class State {
        public double position;
        public double velocity;

        public State(double position, double velocity) {
            this.position = position;
            this.velocity = velocity;
        }
    }

    private double currentPos;
    private double currentVel;
    private boolean initialized = false;

    public void reset(double position, double velocity) {
        this.currentPos = position;
        this.currentVel = velocity;
        this.initialized = true;
    }

    public boolean isInitialized() {
        return initialized;
    }

    public State step(double targetPos, double targetVel,
                      double maxVel, double maxAccel, double maxDecel, double dtSec) {
        if (!initialized) {
            reset(targetPos, targetVel);
            return new State(currentPos, currentVel);
        }

        double dt = MathUtil.clamp(dtSec, 1e-4, 0.1);
        double posErr = targetPos - currentPos;

        // Desired velocity in moving target frame to stop smoothly at targetPos + follow targetVel
        double stopVel = Math.sqrt(2.0 * Math.max(1e-4, maxDecel) * Math.abs(posErr));
        double desiredVel = MathUtil.clamp(targetVel + Math.copySign(stopVel, posErr), -maxVel, maxVel);

        double dv = desiredVel - currentVel;
        boolean accelerating = Math.abs(desiredVel) > Math.abs(currentVel)
                && (desiredVel * currentVel >= 0.0);
        double maxDv = (accelerating ? maxAccel : maxDecel) * dt;

        if (Math.abs(dv) <= maxDv) {
            currentVel = desiredVel;
        } else {
            currentVel += Math.copySign(maxDv, dv);
        }

        double nextPos = currentPos + currentVel * dt;

        // Prevent discrete-time overshoot when crossing targetPos
        if ((posErr > 0.0 && nextPos > targetPos && currentVel >= targetVel)
                || (posErr < 0.0 && nextPos < targetPos && currentVel <= targetVel)) {
            nextPos = targetPos;
            currentVel = targetVel;
        }

        currentPos = nextPos;

        // Snap cleanly if very close and moving toward target
        if (Math.abs(targetPos - currentPos) < 0.03 && Math.abs(currentVel - targetVel) < 0.75) {
            currentPos = targetPos;
            currentVel = targetVel;
        }

        return new State(currentPos, currentVel);
    }

    public double getCurrentPos() {
        return currentPos;
    }

    public double getCurrentVel() {
        return currentVel;
    }
}
