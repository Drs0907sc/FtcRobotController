package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.math.MathUtil;

/**
 * Shared Intake & 2:1 Feeder subsystem ("intake" motor, 4-element storage) with
 * beam_break, distance, and pure-Java HSV color sensor processing.
 */
public class IntakeAndFeederSubsystem {

    public enum Mode {
        IDLE,
        COLLECT,
        FEED_TO_SHOOT_SINGLE,
        FEED_TO_SHOOT_BURST,
        EJECT_REVERSE
    }

    public enum BallColor {
        NONE,
        YELLOW,
        RED,
        BLUE,
        GREEN_OR_OTHER
    }

    private final RobotHardware hw;
    private final RobotConfig cfg;

    private Mode mode = Mode.IDLE;
    private boolean beamBreakTriggered = false;
    private double distanceMm = 999.0;
    private boolean ballAtSensor = false;
    private boolean prevBallAtSensor = false;
    private int estimatedBallCount = 0;

    private final float[] hsv = new float[3];
    private float lastRed = 0f, lastGreen = 0f, lastBlue = 0f;
    private BallColor detectedColor = BallColor.NONE;

    private boolean singleShotSawBall = false;
    private double singleShotWaitTimerSec = 0.0;
    private double singleShotActiveFeedSec = 0.0;
    private int totalShotsFired = 0;
    private double lastCommandPower = 0.0;

    public IntakeAndFeederSubsystem(RobotHardware hw, RobotConfig cfg) {
        this.hw = hw;
        this.cfg = cfg;
    }

    public void init() {
        mode = Mode.IDLE;
        lastCommandPower = 0.0;
        hw.intakeMotor.setPower(0.0);
    }

    public void setMode(Mode newMode) {
        if (this.mode != newMode) {
            this.mode = newMode;
            if (newMode == Mode.FEED_TO_SHOOT_SINGLE) {
                singleShotSawBall = ballAtSensor;
                singleShotWaitTimerSec = 0.0;
                singleShotActiveFeedSec = 0.0;
            }
        }
    }

    public Mode getMode() {
        return mode;
    }

    public void resetBallCount(int count) {
        estimatedBallCount = (int) MathUtil.clamp(count, 0, 4);
    }

    public int getTotalShotsFired() {
        return totalShotsFired;
    }

    public void resetTotalShotsFired() {
        totalShotsFired = 0;
    }

    public void update(double dtSec, boolean allowShootFeed) {
        readSensors();

        // Update ball count on falling edge when feeding out or rising edge when collecting
        if (ballAtSensor && !prevBallAtSensor && mode == Mode.COLLECT) {
            estimatedBallCount = Math.min(4, estimatedBallCount + 1);
        } else if (!ballAtSensor && prevBallAtSensor
                && (mode == Mode.FEED_TO_SHOOT_SINGLE || mode == Mode.FEED_TO_SHOOT_BURST)) {
            estimatedBallCount = Math.max(0, estimatedBallCount - 1);
            totalShotsFired++;
        }
        prevBallAtSensor = ballAtSensor;

        double power = 0.0;
        switch (mode) {
            case COLLECT:
                power = cfg.intakeCollectPower;
                break;
            case EJECT_REVERSE:
                power = cfg.intakeEjectPower;
                break;
            case FEED_TO_SHOOT_SINGLE:
                singleShotWaitTimerSec += dtSec;
                if (allowShootFeed) {
                    singleShotActiveFeedSec += dtSec;
                    power = cfg.intakeFeedPower;
                    if (ballAtSensor) {
                        singleShotSawBall = true;
                    }
                    // Stop once a ball cleared the sensor or after active feed timeout
                    if ((singleShotSawBall && !ballAtSensor && singleShotActiveFeedSec > 0.08)
                            || singleShotActiveFeedSec > 0.45) {
                        power = 0.0;
                        mode = Mode.IDLE;
                    }
                } else if (singleShotWaitTimerSec > 2.5) {
                    // Safety abort if shooter/turret never reached ready state
                    power = 0.0;
                    mode = Mode.IDLE;
                }
                break;
            case FEED_TO_SHOOT_BURST:
                power = allowShootFeed ? cfg.intakeFeedPower : 0.0;
                break;
            case IDLE:
            default:
                power = 0.0;
                break;
        }

        lastCommandPower = MathUtil.clamp(power, -1.0, 1.0);
        hw.intakeMotor.setPower(lastCommandPower);
    }

    private void readSensors() {
        if (hw.beamBreak != null) {
            try {
                boolean state = hw.beamBreak.getState();
                beamBreakTriggered = cfg.beamBreakActiveLow ? !state : state;
            } catch (Throwable ignored) {
            }
        } else {
            beamBreakTriggered = false;
        }

        if (hw.distanceSensor != null) {
            try {
                double d = hw.distanceSensor.getDistance(DistanceUnit.MM);
                if (!Double.isNaN(d) && d > 0.0) {
                    distanceMm = d;
                }
            } catch (Throwable ignored) {
            }
        }

        ballAtSensor = beamBreakTriggered || (hw.distanceSensor != null && distanceMm <= cfg.ballDistanceThresholdMm);

        if (hw.normalizedColorSensor != null) {
            try {
                NormalizedRGBA rgba = hw.normalizedColorSensor.getNormalizedColors();
                lastRed = rgba.red;
                lastGreen = rgba.green;
                lastBlue = rgba.blue;
                MathUtil.rgbToHsv(lastRed, lastGreen, lastBlue, hsv);
                detectedColor = classifyHsv(hsv[0], hsv[1], hsv[2], ballAtSensor);
            } catch (Throwable ignored) {
            }
        } else if (hw.rawColorSensor != null) {
            try {
                int rRaw = Math.max(0, hw.rawColorSensor.red());
                int gRaw = Math.max(0, hw.rawColorSensor.green());
                int bRaw = Math.max(0, hw.rawColorSensor.blue());
                float scale = Math.max(255.0f, (float) Math.max(rRaw, Math.max(gRaw, bRaw)));
                float r = rRaw / scale;
                float g = gRaw / scale;
                float b = bRaw / scale;
                lastRed = r;
                lastGreen = g;
                lastBlue = b;
                MathUtil.rgbToHsv(r, g, b, hsv);
                detectedColor = classifyHsv(hsv[0], hsv[1], hsv[2], ballAtSensor);
            } catch (Throwable ignored) {
            }
        } else {
            detectedColor = BallColor.NONE;
        }
    }

    private BallColor classifyHsv(float hue, float sat, float val, boolean present) {
        if (!present && val < 0.05f) {
            return BallColor.NONE;
        }
        if (sat < 0.22f || val < 0.04f) {
            return BallColor.NONE;
        }
        if (hue >= 32.0f && hue <= 78.0f) {
            return BallColor.YELLOW;
        }
        if (hue < 25.0f || hue >= 330.0f) {
            return BallColor.RED;
        }
        if (hue >= 185.0f && hue <= 265.0f) {
            return BallColor.BLUE;
        }
        return BallColor.GREEN_OR_OTHER;
    }

    public boolean isBeamBreakTriggered() { return beamBreakTriggered; }
    public double getDistanceMm() { return distanceMm; }
    public boolean isBallAtSensor() { return ballAtSensor; }
    public int getEstimatedBallCount() { return estimatedBallCount; }
    public BallColor getDetectedColor() { return detectedColor; }
    public float getHueDeg() { return hsv[0]; }
    public float getSaturation() { return hsv[1]; }
    public float getValue() { return hsv[2]; }
    public float getLastRed() { return lastRed; }
    public float getLastGreen() { return lastGreen; }
    public float getLastBlue() { return lastBlue; }
    public double getLastCommandPower() { return lastCommandPower; }
}
