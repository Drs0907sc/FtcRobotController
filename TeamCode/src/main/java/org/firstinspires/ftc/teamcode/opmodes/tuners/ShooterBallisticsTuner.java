package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.TuningStorage;
import org.firstinspires.ftc.teamcode.math.BallisticsSolver;
import org.firstinspires.ftc.teamcode.math.MathUtil;
import org.firstinspires.ftc.teamcode.subsystems.IntakeAndFeederSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotSuperstructure;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.GamepadEx;

import java.util.Locale;

/**
 * Interactive Shooter Tuner:
 * - Page 1: Distance Shot-Table Builder (live Flywheel speed + Hood angle + 1-shot/4-ball burst test + Record Point)
 *           with Preview PCHIP Auto-Interpolation + Shoot-On-The-Move mode!
 * - Page 2: 1-Button 8-Second Automated Flywheel SysId (kS, kV, kA, kP) + Velocity PIDF tuning
 * - Page 3: Browse/Edit/Delete ShotTable entries & Physics Seed generator
 * Turret automatically stays locked onto the Basket while you drive anywhere on the field!
 */
@TeleOp(name = "3. TUNER: Flywheel SysId & Perfect Shot Table", group = "B_Tuners")
public class ShooterBallisticsTuner extends LinearOpMode {

    private enum Page {
        SHOT_TABLE_BUILDER("1/3: Distance Shot-Table Builder"),
        AUTO_SYSID_AND_PIDF("2/3: Auto Flywheel SysId & PIDF"),
        MANAGE_SHOT_TABLE("3/3: Manage ShotTable Points");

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

    private Page page = Page.SHOT_TABLE_BUILDER;
    private boolean previewAutoInterpolation = false;
    private boolean coarseStep = false;

    private double manualFlywheelVel = 1780.0;
    private double manualHoodPos = 0.40;

    private int sysIdParamIdx = 0;
    private int tableCursor = 0;
    private String statusMsg = "Drive anywhere; turret stays locked on Basket!";

    @Override
    public void runOpMode() {
        robot = new RobotSuperstructure(hardwareMap);
        robot.init(false);
        robot.turret.setMode(TurretSubsystem.Mode.BASKET_LOCK);
        robot.setAutoAimFlywheelAndHood(false);
        robot.setShooterArmed(true);
        robot.shooter.setShotParameters(manualFlywheelVel, manualHoodPos);

        gp1 = new GamepadEx(gamepad1);

        waitForStart();
        if (isStopRequested()) {
            return;
        }
        robot.start();

        while (opModeIsActive()) {
            gp1.update();

            // Always allow driving around field to test different distances & moving shots!
            robot.drive.driveFieldCentric(-gp1.leftY(), -gp1.leftX(), -gp1.rightX(), true, false);

            if (gp1.wasJustPressed(GamepadEx.Button.BACK)) {
                page = page.next();
                if (page != Page.SHOT_TABLE_BUILDER && robot.shooter.isSysIdRunning()) {
                    robot.shooter.cancelAutoSysId();
                }
            }
            if (gp1.wasJustPressed(GamepadEx.Button.LEFT_BUMPER)) {
                coarseStep = !coarseStep;
            }
            if (gp1.wasJustPressed(GamepadEx.Button.Y)) {
                boolean ok = TuningStorage.save(hardwareMap);
                TuningStorage.exportJavaSnippet(robot.cfg);
                statusMsg = ok ? "Saved ShotTable & SysId to disk!" : "Saved in memory (sim disk read-only).";
            }

            if (page == Page.SHOT_TABLE_BUILDER) {
                handleBuilderPage();
            } else if (page == Page.AUTO_SYSID_AND_PIDF) {
                handleSysIdPage();
            } else {
                handleManageTablePage();
            }

            robot.update();
            renderTelemetry();
        }

        robot.stopAll();
    }

    private void handleBuilderPage() {
        if (gp1.isDown(GamepadEx.Button.START) && gp1.wasJustPressed(GamepadEx.Button.A)) {
            previewAutoInterpolation = !previewAutoInterpolation;
            robot.setAutoAimFlywheelAndHood(previewAutoInterpolation);
            robot.setShooterArmed(true);
            statusMsg = previewAutoInterpolation
                    ? "PREVIEW MODE ON: Auto-interpolating ShotTable + SOTM!"
                    : "MANUAL BUILD MODE: Use DPad to dial in FW & Hood.";
        } else if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            if (robot.intake.getMode() == IntakeAndFeederSubsystem.Mode.COLLECT) {
                robot.intake.setMode(IntakeAndFeederSubsystem.Mode.IDLE);
            } else {
                robot.intake.setMode(IntakeAndFeederSubsystem.Mode.COLLECT);
            }
        }

        if (gp1.wasJustPressed(GamepadEx.Button.B)) {
            robot.cfg.shootOnTheMoveEnabled = !robot.cfg.shootOnTheMoveEnabled;
            statusMsg = "SOTM = " + robot.cfg.shootOnTheMoveEnabled;
        }

        if (!previewAutoInterpolation) {
            robot.setAutoAimFlywheelAndHood(false);
            double velStep = coarseStep ? 50.0 : 10.0;
            double hoodStep = coarseStep ? 0.02 : 0.004;

            if (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP)) {
                manualFlywheelVel = MathUtil.clamp(manualFlywheelVel + velStep, 0.0, robot.cfg.flywheelMaxTicksPerSec);
            }
            if (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN)) {
                manualFlywheelVel = MathUtil.clamp(manualFlywheelVel - velStep, 0.0, robot.cfg.flywheelMaxTicksPerSec);
            }
            if (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_RIGHT)) {
                manualHoodPos = MathUtil.clamp(manualHoodPos + hoodStep, robot.cfg.hoodMinPos, robot.cfg.hoodMaxPos);
            }
            if (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_LEFT)) {
                manualHoodPos = MathUtil.clamp(manualHoodPos - hoodStep, robot.cfg.hoodMinPos, robot.cfg.hoodMaxPos);
            }
            robot.shooter.setShotParameters(manualFlywheelVel, manualHoodPos);
        }

        // Fire controls: RT = single test shot; RB + RT = rapid burst
        boolean rtDown = gp1.rightTrigger() > 0.35;
        boolean rbDown = gp1.isDown(GamepadEx.Button.RIGHT_BUMPER);
        if (rbDown && rtDown) {
            robot.setShootRequested(true, false);
        } else {
            robot.setShootRequested(false, false);
            if (gp1.wasJustPressed(GamepadEx.Button.RIGHT_TRIGGER_BTN)) {
                robot.triggerSingleShot();
            }
        }

        // X = Record current distance -> (manualFlywheelVel, manualHoodPos) into ShotTable!
        if (gp1.wasJustPressed(GamepadEx.Button.X)) {
            double distM = robot.getLatestAimSolution().rawDistanceM;
            double estTof = BallisticsSolver.estimateTimeOfFlight(distM, manualHoodPos, robot.cfg);
            robot.cfg.upsertShotPoint(distM, manualFlywheelVel, manualHoodPos, estTof);
            robot.ballistics.rebuildSplines(robot.cfg);
            TuningStorage.save(hardwareMap);
            statusMsg = String.format(Locale.US,
                    "Recorded ShotPoint: %.2fm -> FW=%.0f, Hood=%.3f, ToF=%.2fs (Table size=%d)",
                    distM, manualFlywheelVel, manualHoodPos, estTof, robot.cfg.shotTable.size());
        }
    }

    private void handleSysIdPage() {
        robot.setAutoAimFlywheelAndHood(false);

        if (gp1.wasJustPressed(GamepadEx.Button.X)) {
            if (robot.shooter.isSysIdRunning()) {
                robot.shooter.cancelAutoSysId();
            } else {
                robot.shooter.startAutoSysId();
                statusMsg = "Running 8-second Auto-SysId (3.5V -> 7.0V -> 10.5V)...";
            }
        }
        if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            robot.cfg.useCustomFlywheelControl = !robot.cfg.useCustomFlywheelControl;
            robot.hw.applyMotorConfigurations(robot.cfg);
        }
        if (gp1.wasJustPressed(GamepadEx.Button.B)) {
            robot.cfg.flywheelMotorReversed = !robot.cfg.flywheelMotorReversed;
            robot.hw.applyMotorConfigurations(robot.cfg);
        }

        if (!robot.shooter.isSysIdRunning()) {
            robot.shooter.setShotParameters(manualFlywheelVel, manualHoodPos);
        }

        if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
            sysIdParamIdx = (sysIdParamIdx + 1) % 7;
        } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
            sysIdParamIdx = (sysIdParamIdx + 6) % 7;
        }

        int dir = gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP) ? 1
                : (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN) ? -1 : 0);
        if (dir != 0) {
            double mult = coarseStep ? 5.0 : 1.0;
            switch (sysIdParamIdx) {
                case 0:
                    robot.cfg.flywheelKs = Math.max(0.0, robot.cfg.flywheelKs + dir * 0.02 * mult);
                    break;
                case 1:
                    robot.cfg.flywheelKv = Math.max(0.0001, robot.cfg.flywheelKv + dir * 0.0001 * mult);
                    break;
                case 2:
                    robot.cfg.flywheelKa = Math.max(0.0, robot.cfg.flywheelKa + dir * 0.00005 * mult);
                    break;
                case 3:
                    robot.cfg.flywheelKp = Math.max(0.0, robot.cfg.flywheelKp + dir * 0.0005 * mult);
                    break;
                case 4:
                    robot.cfg.flywheelBangBangErrorThreshold = Math.max(20.0,
                            robot.cfg.flywheelBangBangErrorThreshold + dir * 20.0 * mult);
                    break;
                case 5:
                    robot.cfg.shotLatencyCompSec = MathUtil.clamp(
                            robot.cfg.shotLatencyCompSec + dir * 0.005 * mult, 0.0, 0.25);
                    break;
                case 6:
                    manualFlywheelVel = MathUtil.clamp(
                            manualFlywheelVel + dir * 50.0 * mult, 0.0, robot.cfg.flywheelMaxTicksPerSec);
                    break;
            }
        }
    }

    private void handleManageTablePage() {
        robot.setAutoAimFlywheelAndHood(true);
        robot.setShooterArmed(true);

        int size = robot.cfg.shotTable.size();
        if (size == 0) {
            robot.cfg.resetShotTableToDefaults();
            size = robot.cfg.shotTable.size();
        }
        tableCursor = Math.max(0, Math.min(tableCursor, size - 1));

        if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
            tableCursor = (tableCursor + 1) % size;
        } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
            tableCursor = (tableCursor - 1 + size) % size;
        }

        RobotConfig.ShotPoint pt = robot.cfg.shotTable.get(tableCursor);
        if (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP)) {
            pt.timeOfFlightSec = MathUtil.clamp(pt.timeOfFlightSec + 0.02, 0.05, 2.5);
            robot.ballistics.rebuildSplines(robot.cfg);
        } else if (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN)) {
            pt.timeOfFlightSec = MathUtil.clamp(pt.timeOfFlightSec - 0.02, 0.05, 2.5);
            robot.ballistics.rebuildSplines(robot.cfg);
        }

        // Load cursor point into manual builder so user can re-test or tweak it
        if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            manualFlywheelVel = pt.flywheelTicksPerSec;
            manualHoodPos = pt.hoodPos;
            statusMsg = String.format(Locale.US, "Loaded %.2fm point into Builder.", pt.distanceM);
        }
        // Delete cursor point (keep >= 2 points)
        if (gp1.wasJustPressed(GamepadEx.Button.X) && size > 2) {
            robot.cfg.shotTable.remove(tableCursor);
            tableCursor = Math.max(0, tableCursor - 1);
            robot.ballistics.rebuildSplines(robot.cfg);
            statusMsg = "Deleted point; table size = " + robot.cfg.shotTable.size();
        }
        // Reset table to physics defaults
        if (gp1.isDown(GamepadEx.Button.START) && gp1.wasJustPressed(GamepadEx.Button.B)) {
            robot.cfg.resetShotTableToDefaults();
            robot.ballistics.rebuildSplines(robot.cfg);
            tableCursor = 0;
            statusMsg = "Reset ShotTable to default curve.";
        }
    }

    private void renderTelemetry() {
        BallisticsSolver.AimSolution aim = robot.getLatestAimSolution();
        telemetry.addData("PAGE (Back=Next)", page.title);
        telemetry.addData("Step (LB) | Save (Y)", "%s | %s", coarseStep ? "COARSE" : "FINE", statusMsg);
        telemetry.addData("Basket Dist & Lock", String.format(Locale.US, "Dist=%.2fm (eff %.2fm) | TurretErr=%.1f deg (%s)",
                aim.rawDistanceM, aim.effectiveDistanceM,
                robot.turret.getErrorDeg(), robot.turret.isLockedOnTarget() ? "LOCKED" : "SLEWING"));

        if (page == Page.SHOT_TABLE_BUILDER) {
            telemetry.addData("Mode", previewAutoInterpolation
                    ? "PREVIEW AUTO-INTERPOLATION (Start+A to exit)"
                    : "MANUAL DIAL-IN (Start+A to preview auto curve)");
            telemetry.addData("Flywheel (DPad U/D)", String.format(Locale.US, "Cur=%.0f | Tgt=%.0f | Ready=%s | V=%.2fV",
                    robot.shooter.getCurrentVelocityTicksPerSec(),
                    robot.shooter.getTargetVelocityTicksPerSec(),
                    robot.shooter.isReadyToShoot() ? "YES" : "NO",
                    robot.shooter.getLastCommandVolts()));
            telemetry.addData("Hood (DPad L/R)", String.format(Locale.US, "Pos=%.3f | Est ToF=%.2fs | SOTM(B)=%b",
                    robot.shooter.getTargetHoodPos(), aim.timeOfFlightSec, robot.cfg.shootOnTheMoveEnabled));
            telemetry.addData("Intake / Balls", "%s | Balls=%d | BeamBreak=%b",
                    robot.intake.getMode().name(), robot.intake.getEstimatedBallCount(),
                    robot.intake.isBeamBreakTriggered());
            telemetry.addLine("RT=Test 1 Shot | RB+RT=Burst | A=Intake | X=RECORD ShotPoint Here | Start+A=Preview PCHIP");
        } else if (page == Page.AUTO_SYSID_AND_PIDF) {
            String[] names = {"kS", "kV", "kA", "kP", "BangBangThresh", "LatencyCompSec", "TestVel(ticks/s)"};
            telemetry.addData("Selected [DPad L/R]", "%s (DPad U/D adjusts)", names[sysIdParamIdx]);
            telemetry.addData("SysId Status", "%s | %s",
                    robot.shooter.getSysIdState().name(), robot.shooter.getSysIdSummary());
            telemetry.addData("Flywheel Gains", String.format(Locale.US, "kS=%.3f kV=%.5f kA=%.5f kP=%.5f BB=%.0f Lat=%.3fs",
                    robot.cfg.flywheelKs, robot.cfg.flywheelKv, robot.cfg.flywheelKa,
                    robot.cfg.flywheelKp, robot.cfg.flywheelBangBangErrorThreshold,
                    robot.cfg.shotLatencyCompSec));
            telemetry.addData("Live FW Test", String.format(Locale.US, "Cur=%.0f / Tgt=%.0f | CustomCtrl(A)=%b | Rev(B)=%b",
                    robot.shooter.getCurrentVelocityTicksPerSec(),
                    robot.shooter.getTargetVelocityTicksPerSec(),
                    robot.cfg.useCustomFlywheelControl, robot.cfg.flywheelMotorReversed));
            telemetry.addLine("Press X = Run/Cancel 8s Auto-SysId! | Y = Save Gains");
        } else {
            RobotConfig.ShotPoint pt = robot.cfg.shotTable.get(tableCursor);
            telemetry.addData("Cursor [DPad L/R]", "[%d / %d] Dist=%.2fm -> FW=%.0f t/s | Hood=%.3f | ToF=%.2fs",
                    tableCursor + 1, robot.cfg.shotTable.size(),
                    pt.distanceM, pt.flywheelTicksPerSec, pt.hoodPos, pt.timeOfFlightSec);
            telemetry.addLine("DPad U/D=Adjust ToF | A=Load to Builder | X=Delete Point | Start+B=Reset Defaults");
        }
        telemetry.update();
    }
}
