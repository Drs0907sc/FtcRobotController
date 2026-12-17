package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.auto.AutoActions;
import org.firstinspires.ftc.teamcode.auto.CustomAutoStep;
import org.firstinspires.ftc.teamcode.auto.CustomAutoStorage;
import org.firstinspires.ftc.teamcode.math.MathUtil;
import org.firstinspires.ftc.teamcode.subsystems.RobotSuperstructure;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.GamepadEx;

import java.util.Locale;

/**
 * Interactive Teach-by-Driving Custom Autonomous Recorder, Editor & Live Dry-Run Tester!
 * Drive the robot to each point on the field, pick an action type, press A to record it,
 * edit/trim any step, and run a live Dry-Run right inside the Builder!
 */
@TeleOp(name = "5. BUILDER: Custom Autonomous Recorder & Tester", group = "B_Tuners")
public class CustomAutoBuilderOpMode extends LinearOpMode {

    private enum Page {
        TEACH_AND_RECORD("1/3: Teach & Record Steps on Field"),
        EDIT_STEPS("2/3: Inspect & Edit Steps"),
        SLOTS_AND_DRY_RUN("3/3: Slot Manager, Dry-Run & Export");

        final String title;

        Page(String title) {
            this.title = title;
        }

        Page next() {
            Page[] vals = values();
            return vals[(ordinal() + 1) % vals.length];
        }
    }

    private RobotSuperstructure robot;
    private GamepadEx gp1;

    private Page page = Page.TEACH_AND_RECORD;
    private int activeSlotIdx = 0;

    // Page 1 state
    private CustomAutoStep.StepType pendingType = CustomAutoStep.StepType.DRIVE_STOP;
    private double pendingSpeed = 0.72;
    private double pendingParamSec = 1.6;
    private double pendingLiftMm = 585.0;

    // Page 2 state
    private int editCursor = 0;
    private int editFieldIdx = 0; // 0=speed, 1=paramSec, 2=liftMm

    // Dry-run state
    private boolean dryRunActive = false;
    private AutoActions.SequentialAction dryRunAction = null;

    private String statusMsg = "Drive robot to waypoint & press A to record step!";

    @Override
    public void runOpMode() {
        robot = new RobotSuperstructure(hardwareMap);
        robot.init(false);
        CustomAutoStorage.load(hardwareMap);

        robot.turret.setMode(TurretSubsystem.Mode.BASKET_LOCK);
        robot.setAutoAimFlywheelAndHood(true);
        robot.setShooterArmed(false);

        gp1 = new GamepadEx(gamepad1);

        waitForStart();
        if (isStopRequested()) {
            return;
        }
        robot.start();

        while (opModeIsActive()) {
            gp1.update();

            if (dryRunActive && dryRunAction != null) {
                if (gp1.wasJustPressed(GamepadEx.Button.B)) {
                    dryRunAction.stop(robot);
                    dryRunActive = false;
                    robot.drive.stop();
                    robot.setShooterArmed(false);
                    robot.setShootRequested(false, false);
                    statusMsg = "Dry-Run aborted by user (B).";
                } else {
                    boolean done = dryRunAction.update(robot, robot.getLastDtSec());
                    robot.update();
                    if (done) {
                        dryRunAction.stop(robot);
                        dryRunActive = false;
                        robot.drive.stop();
                        robot.setShooterArmed(false);
                        statusMsg = "Dry-Run COMPLETE!";
                    }
                }
                renderTelemetry();
                continue;
            }

            // Free driving with precision slow mode on Left Trigger
            robot.drive.driveFieldCentric(
                    -gp1.leftY(), -gp1.leftX(), -gp1.rightX(),
                    true, gp1.leftTrigger() > 0.25);

            if (gp1.wasJustPressed(GamepadEx.Button.BACK)) {
                page = page.next();
            }
            if (gp1.wasJustPressed(GamepadEx.Button.Y)) {
                boolean ok = CustomAutoStorage.save(hardwareMap);
                CustomAutoStorage.exportSlotAsJavaCode(activeSlotIdx);
                statusMsg = ok
                        ? "Saved all 3 slots to disk + exported Java!"
                        : "Saved in memory + exported Java!";
            }

            if (page == Page.TEACH_AND_RECORD) {
                handleTeachPage();
            } else if (page == Page.EDIT_STEPS) {
                handleEditPage();
            } else {
                handleSlotAndDryRunPage();
            }

            robot.update();
            renderTelemetry();
        }

        robot.stopAll();
    }

    private void handleTeachPage() {
        CustomAutoStorage.AutoSlot slot = CustomAutoStorage.getSlot(activeSlotIdx);

        if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
            pendingType = pendingType.next();
        } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
            pendingType = pendingType.prev();
        }

        int dir = gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP) ? 1
                : (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN) ? -1 : 0);
        if (dir != 0) {
            if (pendingType == CustomAutoStep.StepType.SHOOT_BURST
                    || pendingType == CustomAutoStep.StepType.WAIT_SECONDS) {
                pendingParamSec = MathUtil.clamp(pendingParamSec + dir * 0.1, 0.2, 10.0);
            } else if (pendingType == CustomAutoStep.StepType.LIFT_SCORE_RELEASE) {
                pendingLiftMm = MathUtil.clamp(pendingLiftMm + dir * 25.0, 50.0, 600.0);
            } else if (pendingType.usesPose()) {
                pendingSpeed = MathUtil.clamp(pendingSpeed + dir * 0.05, 0.25, 1.0);
            }
        }

        if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            CustomAutoStep step = new CustomAutoStep(
                    pendingType,
                    robot.localization.getXM(),
                    robot.localization.getYM(),
                    robot.localization.getHeadingDeg(),
                    pendingSpeed,
                    pendingParamSec,
                    pendingLiftMm);
            slot.steps.add(step);
            editCursor = slot.steps.size() - 1;
            CustomAutoStorage.save(hardwareMap);
            statusMsg = "Added: " + step.toSummaryString(slot.steps.size());
        } else if (gp1.wasJustPressed(GamepadEx.Button.X)) {
            slot.startXM = robot.localization.getXM();
            slot.startYM = robot.localization.getYM();
            slot.startHeadingDeg = robot.localization.getHeadingDeg();
            CustomAutoStorage.save(hardwareMap);
            statusMsg = String.format(Locale.US, "Slot %d Start Pose set: (%.2f, %.2f)m @ %.1f deg",
                    activeSlotIdx + 1, slot.startXM, slot.startYM, slot.startHeadingDeg);
        } else if (gp1.wasJustPressed(GamepadEx.Button.RIGHT_BUMPER) && !slot.steps.isEmpty()) {
            slot.steps.remove(slot.steps.size() - 1);
            editCursor = Math.max(0, slot.steps.size() - 1);
            CustomAutoStorage.save(hardwareMap);
            statusMsg = "Removed last step. Remaining: " + slot.steps.size();
        }
    }

    private void handleEditPage() {
        CustomAutoStorage.AutoSlot slot = CustomAutoStorage.getSlot(activeSlotIdx);
        if (slot.steps.isEmpty()) {
            return;
        }
        editCursor = Math.max(0, Math.min(editCursor, slot.steps.size() - 1));

        if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
            editCursor = (editCursor + 1) % slot.steps.size();
        } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
            editCursor = (editCursor - 1 + slot.steps.size()) % slot.steps.size();
        }
        if (gp1.wasJustPressed(GamepadEx.Button.LEFT_BUMPER)) {
            editFieldIdx = (editFieldIdx + 1) % 3;
        }

        CustomAutoStep st = slot.steps.get(editCursor);
        int dir = gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP) ? 1
                : (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN) ? -1 : 0);
        if (dir != 0) {
            if (editFieldIdx == 0) {
                st.speed = MathUtil.clamp(st.speed + dir * 0.05, 0.25, 1.0);
            } else if (editFieldIdx == 1) {
                st.paramSec = MathUtil.clamp(st.paramSec + dir * 0.1, 0.2, 10.0);
            } else {
                st.liftMm = MathUtil.clamp(st.liftMm + dir * 25.0, 0.0, 600.0);
            }
        }

        if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            st.xM = robot.localization.getXM();
            st.yM = robot.localization.getYM();
            st.headingDeg = robot.localization.getHeadingDeg();
            CustomAutoStorage.save(hardwareMap);
            statusMsg = "Updated step " + (editCursor + 1) + " pose to current robot position.";
        } else if (gp1.wasJustPressed(GamepadEx.Button.X)) {
            slot.steps.remove(editCursor);
            editCursor = Math.max(0, Math.min(editCursor, slot.steps.size() - 1));
            CustomAutoStorage.save(hardwareMap);
            statusMsg = "Deleted step. Count = " + slot.steps.size();
        }
    }

    private void handleSlotAndDryRunPage() {
        if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
            activeSlotIdx = (activeSlotIdx + 1) % CustomAutoStorage.SLOT_COUNT;
            editCursor = 0;
        } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
            activeSlotIdx = (activeSlotIdx - 1 + CustomAutoStorage.SLOT_COUNT) % CustomAutoStorage.SLOT_COUNT;
            editCursor = 0;
        }

        CustomAutoStorage.AutoSlot slot = CustomAutoStorage.getSlot(activeSlotIdx);
        if (gp1.isDown(GamepadEx.Button.START) && gp1.wasJustPressed(GamepadEx.Button.A)) {
            if (slot.steps.isEmpty()) {
                statusMsg = "Slot is empty! Record steps on Page 1 first.";
            } else {
                robot.localization.setPose(slot.startXM, slot.startYM, slot.startHeadingDeg);
                dryRunAction = CustomAutoStorage.compileSlot(activeSlotIdx, false, 1.0, 0.0);
                dryRunAction.start(robot);
                dryRunActive = true;
                statusMsg = "DRY-RUN ACTIVE! Press B anytime to ABORT.";
            }
        } else if (gp1.isDown(GamepadEx.Button.START) && gp1.wasJustPressed(GamepadEx.Button.X)) {
            slot.steps.clear();
            CustomAutoStorage.save(hardwareMap);
            statusMsg = "Cleared all steps in " + slot.name;
        }
    }

    private void renderTelemetry() {
        CustomAutoStorage.AutoSlot slot = CustomAutoStorage.getSlot(activeSlotIdx);
        telemetry.addData("PAGE (Back=Next | Y=Save)", "%s | Slot=%s (%d steps)",
                page.title, slot.name, slot.steps.size());
        telemetry.addData("Status", statusMsg);
        telemetry.addData("Live Pose", String.format(Locale.US, "X=%.2fm Y=%.2fm H=%.1f deg | Dist=%.2fm",
                robot.localization.getXM(), robot.localization.getYM(),
                robot.localization.getHeadingDeg(),
                robot.getLatestAimSolution().rawDistanceM));

        if (dryRunActive && dryRunAction != null) {
            telemetry.addData("DRY-RUN PROGRESS", dryRunAction.getProgressString());
            telemetry.addLine("PRESS B TO ABORT DRY-RUN!");
            telemetry.update();
            return;
        }

        if (page == Page.TEACH_AND_RECORD) {
            telemetry.addData("Next Step [DPad L/R]", "%s (spd=%.2f | time=%.1fs | lift=%.0fmm)",
                    pendingType.label, pendingSpeed, pendingParamSec, pendingLiftMm);
            telemetry.addData("Slot Start Pose", String.format(Locale.US, "(%.2f, %.2f)m @ %.1f deg",
                    slot.startXM, slot.startYM, slot.startHeadingDeg));
            if (!slot.steps.isEmpty()) {
                telemetry.addData("Last Step", slot.steps.get(slot.steps.size() - 1).toSummaryString(slot.steps.size()));
            }
            telemetry.addLine("A=Record Step Here | X=Set Start Pose | RB=Undo Last | DPad U/D=Adjust Param");
        } else if (page == Page.EDIT_STEPS) {
            if (slot.steps.isEmpty()) {
                telemetry.addLine("No steps in slot. Go to Page 1 to record steps.");
            } else {
                String[] fNames = {"Speed", "Time(s)", "Lift(mm)"};
                CustomAutoStep st = slot.steps.get(editCursor);
                telemetry.addData("Editing Step [DPad L/R]", st.toSummaryString(editCursor + 1));
                telemetry.addData("Param (LB switch, DPad U/D)", "%s", fNames[editFieldIdx]);
                telemetry.addLine("A=Overwrite Pose w/ Current Robot Pose | X=Delete Step");
            }
        } else {
            telemetry.addData("Selected Slot [DPad L/R]", "%s | Steps=%d | Storage=%s",
                    slot.name, slot.steps.size(), CustomAutoStorage.getLastStoragePath());
            int previewCount = Math.min(4, slot.steps.size());
            for (int i = 0; i < previewCount; i++) {
                telemetry.addData("Step " + (i + 1), slot.steps.get(i).toSummaryString(i + 1));
            }
            telemetry.addLine("Start+A = RUN LIVE DRY-RUN! | Start+X = Clear Slot | Y = Save & Export Java");
        }
        telemetry.update();
    }
}
