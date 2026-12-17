package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Edge-triggered and auto-repeating Gamepad wrapper for crisp TeleOp & Tuner controls.
 */
public class GamepadEx {

    public enum Button {
        A, B, X, Y,
        DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT,
        LEFT_BUMPER, RIGHT_BUMPER,
        START, BACK,
        LEFT_STICK_BTN, RIGHT_STICK_BTN,
        LEFT_TRIGGER_BTN, RIGHT_TRIGGER_BTN
    }

    private final Gamepad gp;
    private final boolean[] prev = new boolean[Button.values().length];
    private final boolean[] curr = new boolean[Button.values().length];
    private final double[] holdStartSec = new double[Button.values().length];
    private final double[] lastRepeatSec = new double[Button.values().length];
    private final ElapsedTime clock = new ElapsedTime();

    private static final double INITIAL_REPEAT_DELAY_SEC = 0.30;
    private static final double REPEAT_PERIOD_SEC = 0.09;

    public GamepadEx(Gamepad gp) {
        this.gp = gp;
        this.clock.reset();
    }

    public void update() {
        double now = clock.seconds();
        for (Button b : Button.values()) {
            int idx = b.ordinal();
            prev[idx] = curr[idx];
            curr[idx] = readRaw(b);
            if (curr[idx] && !prev[idx]) {
                holdStartSec[idx] = now;
                lastRepeatSec[idx] = now;
            }
        }
    }

    public boolean isDown(Button b) {
        return curr[b.ordinal()];
    }

    public boolean wasJustPressed(Button b) {
        int idx = b.ordinal();
        return curr[idx] && !prev[idx];
    }

    /**
     * Returns true on initial press AND periodically while held (ideal for tuner D-pad adjustments).
     */
    public boolean wasPressedOrRepeated(Button b) {
        int idx = b.ordinal();
        if (!curr[idx]) {
            return false;
        }
        if (!prev[idx]) {
            return true;
        }
        double now = clock.seconds();
        if ((now - holdStartSec[idx]) >= INITIAL_REPEAT_DELAY_SEC
                && (now - lastRepeatSec[idx]) >= REPEAT_PERIOD_SEC) {
            lastRepeatSec[idx] = now;
            return true;
        }
        return false;
    }

    public double leftX() { return (gp != null) ? gp.left_stick_x : 0.0; }
    public double leftY() { return (gp != null) ? gp.left_stick_y : 0.0; }
    public double rightX() { return (gp != null) ? gp.right_stick_x : 0.0; }
    public double rightY() { return (gp != null) ? gp.right_stick_y : 0.0; }
    public double leftTrigger() { return (gp != null) ? gp.left_trigger : 0.0; }
    public double rightTrigger() { return (gp != null) ? gp.right_trigger : 0.0; }

    private boolean readRaw(Button b) {
        if (gp == null) {
            return false;
        }
        switch (b) {
            case A: return gp.a;
            case B: return gp.b;
            case X: return gp.x;
            case Y: return gp.y;
            case DPAD_UP: return gp.dpad_up;
            case DPAD_DOWN: return gp.dpad_down;
            case DPAD_LEFT: return gp.dpad_left;
            case DPAD_RIGHT: return gp.dpad_right;
            case LEFT_BUMPER: return gp.left_bumper;
            case RIGHT_BUMPER: return gp.right_bumper;
            case START: return gp.start;
            case BACK: return gp.back;
            case LEFT_STICK_BTN: return gp.left_stick_button;
            case RIGHT_STICK_BTN: return gp.right_stick_button;
            case LEFT_TRIGGER_BTN: return gp.left_trigger > 0.35f;
            case RIGHT_TRIGGER_BTN: return gp.right_trigger > 0.35f;
            default: return false;
        }
    }
}
