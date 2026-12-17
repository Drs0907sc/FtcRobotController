package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.AutoActions;
import org.firstinspires.ftc.teamcode.auto.AutoRoutineBuilder;
import org.firstinspires.ftc.teamcode.auto.CustomAutoStorage;
import org.firstinspires.ftc.teamcode.config.TuningStorage;
import org.firstinspires.ftc.teamcode.math.MathUtil;
import org.firstinspires.ftc.teamcode.subsystems.RobotSuperstructure;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.GamepadEx;

import java.util.Locale;

/**
 * Competition Custom & Multi-Strategy Autonomous OpMode.
 * Features an interactive Gamepad1 pre-match menu during INIT to choose:
 * - Strategy (Custom Slot 1..3 recorded in CustomAutoBuilderOpMode OR 3 Built-in Presets)
 * - Alliance (RED / BLUE) + Y-Axis Mirroring
 * - Start Delay (0..10s) & Speed Scale (40%..100%)
 * - Optional Pinpoint Pose Reset to Slot/Config Start
 */
@Autonomous(name = "Auto: Custom & Multi-Strategy Autonomous", group = "A_Competition")
public class CustomAutonomousOpMode extends LinearOpMode {

    private enum Strategy {
        CUSTOM_SLOT_1("Custom Slot 1"),
        CUSTOM_SLOT_2("Custom Slot 2"),
        CUSTOM_SLOT_3("Custom Slot 3"),
        PRESET_MULTI_CYCLE("Preset: Aggressive Multi-Cycle"),
        PRESET_SHOOT_AND_LIFT("Preset: Hybrid Shoot + Lift"),
        PRESET_SAFE_PRELOAD_PARK("Preset: Safe Preload + Park");

        final String label;

        Strategy(String label) {
            this.label = label;
        }

        Strategy next() {
            Strategy[] vals = values();
            return vals[(ordinal() + 1) % vals.length];
        }

        Strategy prev() {
            Strategy[] vals = values();
            return vals[(ordinal() - 1 + vals.length) % vals.length];
        }
    }

    private Strategy selectedStrategy = Strategy.CUSTOM_SLOT_1;
    private boolean mirrorY = false;
    private double startDelaySec = 0.0;
    private double speedScale = 1.0;
    private boolean resetPoseToSlotStart = true;

    private int menuCursor = 0; // 0=Strategy, 1=Alliance, 2=MirrorY, 3=Delay, 4=Speed, 5=ResetPose

    @Override
    public void runOpMode() {
        RobotSuperstructure robot = new RobotSuperstructure(hardwareMap);
        robot.init(false);
        CustomAutoStorage.load(hardwareMap);

        robot.turret.setMode(TurretSubsystem.Mode.BASKET_LOCK);
        robot.setAutoAimFlywheelAndHood(true);
        robot.setShooterArmed(false);

        GamepadEx gp1 = new GamepadEx(gamepad1);

        while (opModeInInit()) {
            gp1.update();
            robot.updateSensorsOnly();

            if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
                menuCursor = (menuCursor + 1) % 6;
            } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
                menuCursor = (menuCursor + 5) % 6;
            }

            int dir = gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP) ? 1
                    : (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN) ? -1 : 0);
            if (dir != 0) {
                switch (menuCursor) {
                    case 0:
                        selectedStrategy = (dir > 0) ? selectedStrategy.next() : selectedStrategy.prev();
                        break;
                    case 1:
                        robot.cfg.isRedAlliance = !robot.cfg.isRedAlliance;
                        robot.cfg.syncActiveBasketWithAlliance();
                        TuningStorage.save(hardwareMap);
                        break;
                    case 2:
                        mirrorY = !mirrorY;
                        break;
                    case 3:
                        startDelaySec = MathUtil.clamp(startDelaySec + dir * 0.5, 0.0, 10.0);
                        break;
                    case 4:
                        speedScale = MathUtil.clamp(speedScale + dir * 0.10, 0.40, 1.0);
                        break;
                    case 5:
                        resetPoseToSlotStart = !resetPoseToSlotStart;
                        break;
                }
            }

            String[] fields = {"Strategy", "Alliance", "Mirror Y", "Start Delay", "Speed Scale", "Reset Pose"};
            telemetry.addLine("=== CUSTOM AUTONOMOUS MENU (DPad L/R = Field, U/D = Change) ===");
            telemetry.addData("Selected Field", ">>> " + fields[menuCursor] + " <<<");
            telemetry.addData("1. Strategy", selectedStrategy.label + getStrategyDetail());
            telemetry.addData("2. Alliance", "%s | Basket=(%.2f, %.2f)m",
                    robot.cfg.isRedAlliance ? "RED" : "BLUE",
                    robot.cfg.basketX_m, robot.cfg.basketY_m);
            telemetry.addData("3. Mirror Y", mirrorY ? "ON (Blue/Mirrored)" : "OFF");
            telemetry.addData("4. Start Delay", "%.1f s", startDelaySec);
            telemetry.addData("5. Speed Scale", "%.0f%%", speedScale * 100.0);
            telemetry.addData("6. Reset Pose", resetPoseToSlotStart ? "YES (to Start Pose)" : "NO (Keep Pinpoint)");
            telemetry.addData("Live Pinpoint", String.format(Locale.US, "X=%.2fm Y=%.2fm H=%.1f deg | Vbat=%.2fV",
                    robot.localization.getXM(), robot.localization.getYM(),
                    robot.localization.getHeadingDeg(), robot.hw.getBatteryVoltage()));
            telemetry.update();
        }

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        // Apply start pose if requested
        if (resetPoseToSlotStart) {
            if (selectedStrategy.ordinal() <= 2) {
                CustomAutoStorage.AutoSlot slot = CustomAutoStorage.getSlot(selectedStrategy.ordinal());
                double sy = mirrorY ? -slot.startYM : slot.startYM;
                double sh = mirrorY ? -slot.startHeadingDeg : slot.startHeadingDeg;
                robot.localization.setPose(slot.startXM, sy, sh);
            } else {
                double sy = mirrorY ? -robot.cfg.startY_m : robot.cfg.startY_m;
                double sh = mirrorY ? -robot.cfg.startHeadingDeg : robot.cfg.startHeadingDeg;
                robot.localization.setPose(robot.cfg.startX_m, sy, sh);
            }
        }

        AutoActions.SequentialAction routine = compileSelectedStrategy(robot);
        robot.start();
        routine.start(robot);

        ElapsedTime matchTimer = new ElapsedTime();
        matchTimer.reset();

        boolean done = false;
        while (opModeIsActive() && !done) {
            done = routine.update(robot, robot.getLastDtSec());
            robot.update();

            telemetry.addData("Running", selectedStrategy.label + " (" + String.format(Locale.US, "%.1fs", matchTimer.seconds()) + ")");
            telemetry.addData("Action", routine.getProgressString());
            telemetry.addData("Pose", String.format(Locale.US, "X=%.2fm Y=%.2fm H=%.1f deg | Dist=%.2fm",
                    robot.localization.getXM(), robot.localization.getYM(),
                    robot.localization.getHeadingDeg(), robot.getLatestAimSolution().rawDistanceM));
            telemetry.addData("Turret & FW", String.format(Locale.US, "TurretErr=%.1f deg (Lock=%b) | FW=%.0f/%.0f | Shots=%d",
                    robot.turret.getErrorDeg(), robot.turret.isLockedOnTarget(),
                    robot.shooter.getCurrentVelocityTicksPerSec(),
                    robot.shooter.getTargetVelocityTicksPerSec(),
                    robot.intake.getTotalShotsFired()));
            telemetry.update();
        }

        routine.stop(robot);
        robot.stopAll();
    }

    private AutoActions.SequentialAction compileSelectedStrategy(RobotSuperstructure robot) {
        switch (selectedStrategy) {
            case CUSTOM_SLOT_1:
                return CustomAutoStorage.compileSlot(0, mirrorY, speedScale, startDelaySec);
            case CUSTOM_SLOT_2:
                return CustomAutoStorage.compileSlot(1, mirrorY, speedScale, startDelaySec);
            case CUSTOM_SLOT_3:
                return CustomAutoStorage.compileSlot(2, mirrorY, speedScale, startDelaySec);
            case PRESET_MULTI_CYCLE:
                return AutoRoutineBuilder.buildPresetAggressiveMultiCycle(
                        robot.cfg, mirrorY, speedScale, startDelaySec);
            case PRESET_SHOOT_AND_LIFT:
                return AutoRoutineBuilder.buildPresetHybridShootAndLift(
                        robot.cfg, mirrorY, speedScale, startDelaySec);
            case PRESET_SAFE_PRELOAD_PARK:
            default:
                return AutoRoutineBuilder.buildPresetSafePreloadAndPark(
                        robot.cfg, mirrorY, speedScale, startDelaySec);
        }
    }

    private String getStrategyDetail() {
        if (selectedStrategy.ordinal() <= 2) {
            CustomAutoStorage.AutoSlot slot = CustomAutoStorage.getSlot(selectedStrategy.ordinal());
            return String.format(Locale.US, " [%d steps, start=(%.2f, %.2f)m]",
                    slot.steps.size(), slot.startXM, slot.startYM);
        }
        return " [Built-in]";
    }
}
