package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.GoBildaMotorPreset;
import org.firstinspires.ftc.teamcode.config.TurretRatioModel;
import org.firstinspires.ftc.teamcode.config.TuningStorage;
import org.firstinspires.ftc.teamcode.math.BallisticsSolver;
import org.firstinspires.ftc.teamcode.math.MathUtil;
import org.firstinspires.ftc.teamcode.subsystems.RobotSuperstructure;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.GamepadEx;

import java.util.Locale;

/**
 * Interactive Modular Turret Ratio, 2-Ray Basket Triangulator & Basket-Lock PIDF Tuner.
 * You can drive & spin the robot freely at ALL times using Left Stick + Right Stick X!
 */
@TeleOp(name = "2. TUNER: Turret Ratio & Basket Lock", group = "B_Tuners")
public class TurretRatioAndLockTuner extends LinearOpMode {

    private enum Page {
        RATIO_AND_GYRO_CAL("1/4: Modular Ratio & Pinpoint Gyro Auto-Cal"),
        BASKET_TRIANGULATOR("2/4: 2-Ray Basket Triangulator & Goal XY"),
        LOCK_PIDF_AND_FF("3/4: Live Basket-Lock PIDF + Omega FF"),
        SAVE_AND_EXPORT("4/4: Save Config & Java Snippet");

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

    private Page page = Page.RATIO_AND_GYRO_CAL;
    private int paramIndex = 0;
    private int stepTier = 1; // 0=Fine (0.1x), 1=Normal (1x), 2=Coarse (10x)

    // Pinpoint Gyro Re-Aim Calibration state
    private boolean gyroCalArmed = false;
    private int gyroCalTicks0 = 0;
    private double gyroCalUnwrappedHeading0 = 0.0;
    private double refCalAngleDeg = 90.0;
    private String calStatus = "Ready. Use Triggers to jog turret; Start+X = Zero here.";

    // Page 2 quick distance
    private double quickSetDistM = 2.0;

    // Page 3 peak tracking error meter
    private double peakLockErrorDeg = 0.0;
    private String saveNotice = "";

    @Override
    public void runOpMode() {
        robot = new RobotSuperstructure(hardwareMap);
        robot.init(false);
        robot.turret.setMode(TurretSubsystem.Mode.MANUAL_VOLTS);
        robot.setAutoAimFlywheelAndHood(false);

        gp1 = new GamepadEx(gamepad1);

        waitForStart();
        if (isStopRequested()) {
            return;
        }
        robot.start();

        while (opModeIsActive()) {
            gp1.update();

            // Always allow driving + spinning robot to test turret!
            robot.drive.driveFieldCentric(-gp1.leftY(), -gp1.leftX(), -gp1.rightX(), true, false);

            // Global Tuner Controls
            if (gp1.wasJustPressed(GamepadEx.Button.BACK)) {
                page = page.next();
                paramIndex = 0;
                if (page == Page.LOCK_PIDF_AND_FF) {
                    robot.turret.setMode(TurretSubsystem.Mode.BASKET_LOCK);
                    peakLockErrorDeg = 0.0;
                } else {
                    robot.turret.setMode(TurretSubsystem.Mode.MANUAL_VOLTS);
                }
            }
            if (gp1.wasJustPressed(GamepadEx.Button.LEFT_BUMPER)) {
                stepTier = (stepTier + 1) % 3;
            }
            if (gp1.wasJustPressed(GamepadEx.Button.Y)) {
                boolean diskOk = TuningStorage.save(hardwareMap);
                TuningStorage.exportJavaSnippet(robot.cfg);
                saveNotice = diskOk
                        ? "Saved to disk + memory!"
                        : "Saved in memory (disk read-only in sim).";
            }

            double stepMult = (stepTier == 0) ? 0.1 : (stepTier == 2 ? 10.0 : 1.0);

            switch (page) {
                case RATIO_AND_GYRO_CAL:
                    handlePage1(stepMult);
                    break;
                case BASKET_TRIANGULATOR:
                    handlePage2(stepMult);
                    break;
                case LOCK_PIDF_AND_FF:
                    handlePage3(stepMult);
                    break;
                case SAVE_AND_EXPORT:
                    handlePage4();
                    break;
            }

            robot.update();

            if (page == Page.LOCK_PIDF_AND_FF) {
                peakLockErrorDeg = Math.max(peakLockErrorDeg, Math.abs(robot.turret.getErrorDeg()));
            }

            renderTelemetry();
        }

        robot.stopAll();
    }

    private void handlePage1(double stepMult) {
        double jogVolts = (gp1.leftTrigger() - gp1.rightTrigger()) * 5.5;
        robot.turret.setManualVolts(jogVolts);

        if (gp1.isDown(GamepadEx.Button.START) && gp1.wasJustPressed(GamepadEx.Button.X)) {
            robot.turret.zeroEncoderHere();
            calStatus = "Zeroed turret encoder here (0 deg = current pose).";
        } else if (gp1.isDown(GamepadEx.Button.START) && gp1.wasJustPressed(GamepadEx.Button.A)) {
            if (refCalAngleDeg < 100.0) {
                refCalAngleDeg = 180.0;
            } else if (refCalAngleDeg < 200.0) {
                refCalAngleDeg = 360.0;
            } else {
                refCalAngleDeg = 90.0;
            }
            calStatus = String.format(Locale.US, "Fixed ref angle set to %.0f deg.", refCalAngleDeg);
        } else if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            if (!gyroCalArmed) {
                gyroCalTicks0 = robot.turret.getRawTicks();
                gyroCalUnwrappedHeading0 = robot.localization.getUnwrappedHeadingDeg();
                gyroCalArmed = true;
                calStatus = "STEP 1 OK! Spin chassis 45-120 deg, re-aim turret w/ Triggers, press A!";
            } else {
                int ticks1 = robot.turret.getRawTicks();
                double h1 = robot.localization.getUnwrappedHeadingDeg();
                double deltaRobotDeg = h1 - gyroCalUnwrappedHeading0;
                double expectedTurretDeltaDeg = -deltaRobotDeg;
                double deltaTicks = ticks1 - gyroCalTicks0;

                if (Math.abs(deltaRobotDeg) < 15.0 || Math.abs(deltaTicks) < 10.0) {
                    calStatus = String.format(Locale.US,
                            "Move more! dHeading=%.1f deg, dTicks=%.0f. Try again.",
                            deltaRobotDeg, deltaTicks);
                    gyroCalArmed = false;
                } else {
                    double tpd = Math.abs(deltaTicks) / Math.abs(expectedTurretDeltaDeg);
                    int sign = ((deltaTicks * expectedTurretDeltaDeg) >= 0.0) ? 1 : -1;
                    robot.cfg.turretEncoderSign = sign;
                    TurretRatioModel model = robot.cfg.buildTurretRatioModel();
                    model.setDirectTicksPerDegree(tpd);
                    robot.cfg.applyTurretRatioModel(model);
                    gyroCalArmed = false;
                    calStatus = String.format(Locale.US,
                            "AUTO-CALIBRATED! %.4f ticks/deg | sign=%+d | implied extRatio=%.3f:1",
                            tpd, sign, model.getImpliedExternalRatio(robot.cfg.turretMotorPreset));
                }
            }
        } else if (gp1.wasJustPressed(GamepadEx.Button.X)) {
            double deltaTicks = robot.turret.getRawTicks() - robot.turret.getZeroOffsetTicks();
            if (Math.abs(deltaTicks) < 15.0) {
                calStatus = "Jog turret to " + refCalAngleDeg + " deg from zero first!";
            } else {
                double tpd = Math.abs(deltaTicks) / refCalAngleDeg;
                int sign = (deltaTicks >= 0.0) ? 1 : -1;
                robot.cfg.turretEncoderSign = sign;
                TurretRatioModel model = robot.cfg.buildTurretRatioModel();
                model.setDirectTicksPerDegree(tpd);
                robot.cfg.applyTurretRatioModel(model);
                calStatus = String.format(Locale.US,
                        "FIXED %.0f deg CAL! %.4f ticks/deg | sign=%+d | extRatio=%.3f:1",
                        refCalAngleDeg, tpd, sign, model.getImpliedExternalRatio(robot.cfg.turretMotorPreset));
            }
        }

        if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
            paramIndex = (paramIndex + 1) % 6;
        } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
            paramIndex = (paramIndex + 5) % 6;
        }

        int dir = gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP) ? 1
                : (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN) ? -1 : 0);
        if (dir != 0) {
            TurretRatioModel model = robot.cfg.buildTurretRatioModel();
            switch (paramIndex) {
                case 0:
                    GoBildaMotorPreset p = (dir > 0)
                            ? robot.cfg.turretMotorPreset.next()
                            : robot.cfg.turretMotorPreset.prev();
                    model.setPresetAndExternalRatio(p, robot.cfg.turretExternalRatio);
                    robot.cfg.applyTurretRatioModel(model);
                    break;
                case 1:
                    double newExt = Math.max(0.1, robot.cfg.turretExternalRatio + dir * 0.05 * stepMult);
                    model.setPresetAndExternalRatio(robot.cfg.turretMotorPreset, newExt);
                    robot.cfg.applyTurretRatioModel(model);
                    break;
                case 2:
                    double newTpd = Math.max(0.05, model.getEffectiveTicksPerDegree() + dir * 0.05 * stepMult);
                    model.setDirectTicksPerDegree(newTpd);
                    robot.cfg.applyTurretRatioModel(model);
                    break;
                case 3:
                    robot.cfg.turretMotorReversed = !robot.cfg.turretMotorReversed;
                    robot.hw.applyMotorConfigurations(robot.cfg);
                    break;
                case 4:
                    robot.cfg.turretEncoderSign = -robot.cfg.turretEncoderSign;
                    break;
                case 5:
                    robot.cfg.turretMountOffsetDeg = MathUtil.wrapDegrees(
                            robot.cfg.turretMountOffsetDeg + dir * 1.0 * stepMult);
                    break;
            }
        }
    }

    private void handlePage2(double stepMult) {
        double jogVolts = (gp1.leftTrigger() - gp1.rightTrigger()) * 5.5;
        robot.turret.setManualVolts(jogVolts);

        if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            robot.localization.recordTriangulationRay1(robot.turret.getWorldAngleRad());
        } else if (gp1.wasJustPressed(GamepadEx.Button.X)) {
            robot.localization.recordTriangulationRay2AndSolve(robot.turret.getWorldAngleRad());
        } else if (gp1.wasJustPressed(GamepadEx.Button.B)) {
            robot.localization.setBasketAlongCurrentAim(robot.turret.getWorldAngleRad(), quickSetDistM);
        }

        if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
            paramIndex = (paramIndex + 1) % 5;
        } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
            paramIndex = (paramIndex + 4) % 5;
        }

        int dir = gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP) ? 1
                : (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN) ? -1 : 0);
        if (dir != 0) {
            switch (paramIndex) {
                case 0:
                    robot.cfg.basketX_m += dir * 0.05 * stepMult;
                    robot.cfg.storeActiveBasketToAlliance();
                    break;
                case 1:
                    robot.cfg.basketY_m += dir * 0.05 * stepMult;
                    robot.cfg.storeActiveBasketToAlliance();
                    break;
                case 2:
                    robot.cfg.basketZ_m = MathUtil.clamp(robot.cfg.basketZ_m + dir * 0.02 * stepMult, 0.2, 2.5);
                    break;
                case 3:
                    quickSetDistM = MathUtil.clamp(quickSetDistM + dir * 0.1 * stepMult, 0.5, 5.5);
                    break;
                case 4:
                    robot.cfg.isRedAlliance = !robot.cfg.isRedAlliance;
                    robot.cfg.syncActiveBasketWithAlliance();
                    break;
            }
        }
    }

    private void handlePage3(double stepMult) {
        robot.turret.setMode(TurretSubsystem.Mode.BASKET_LOCK);

        if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            peakLockErrorDeg = 0.0;
        }
        if (gp1.wasJustPressed(GamepadEx.Button.X)) {
            robot.cfg.shootOnTheMoveEnabled = !robot.cfg.shootOnTheMoveEnabled;
        }
        if (gp1.wasJustPressed(GamepadEx.Button.B)) {
            robot.cfg.turretContinuousRotation = !robot.cfg.turretContinuousRotation;
        }

        if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
            paramIndex = (paramIndex + 1) % 8;
        } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
            paramIndex = (paramIndex + 7) % 8;
        }

        int dir = gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP) ? 1
                : (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN) ? -1 : 0);
        if (dir != 0) {
            TurretRatioModel model = robot.cfg.buildTurretRatioModel();
            switch (paramIndex) {
                case 0:
                    robot.cfg.turretKp = Math.max(0.0, robot.cfg.turretKp + dir * 0.01 * stepMult);
                    break;
                case 1:
                    robot.cfg.turretKd = Math.max(0.0, robot.cfg.turretKd + dir * 0.002 * stepMult);
                    break;
                case 2:
                    robot.cfg.turretKv = Math.max(0.0, robot.cfg.turretKv + dir * 0.002 * stepMult);
                    break;
                case 3:
                    robot.cfg.turretKs = Math.max(0.0, robot.cfg.turretKs + dir * 0.02 * stepMult);
                    break;
                case 4:
                    robot.cfg.turretKi = Math.max(0.0, robot.cfg.turretKi + dir * 0.002 * stepMult);
                    break;
                case 5:
                    double tpd = Math.max(0.05, model.getEffectiveTicksPerDegree() + dir * 0.02 * stepMult);
                    model.setDirectTicksPerDegree(tpd);
                    robot.cfg.applyTurretRatioModel(model);
                    break;
                case 6:
                    robot.cfg.turretMountOffsetDeg = MathUtil.wrapDegrees(
                            robot.cfg.turretMountOffsetDeg + dir * 0.5 * stepMult);
                    break;
                case 7:
                    robot.cfg.turretMaxAngleDeg = MathUtil.clamp(
                            robot.cfg.turretMaxAngleDeg + dir * 5.0 * stepMult, 90.0, 360.0);
                    robot.cfg.turretMinAngleDeg = -robot.cfg.turretMaxAngleDeg;
                    break;
            }
        }
    }

    private void handlePage4() {
        robot.turret.setMode(TurretSubsystem.Mode.BASKET_LOCK);
        if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            robot.cfg.turretKp = 0.16;
            robot.cfg.turretKi = 0.01;
            robot.cfg.turretKd = 0.012;
            robot.cfg.turretKv = 0.032;
            robot.cfg.turretKs = 0.25;
            saveNotice = "Reset turret PIDF gains to defaults.";
        }
    }

    private void renderTelemetry() {
        String tierStr = (stepTier == 0) ? "0.1x (FINE)" : (stepTier == 2 ? "10x (COARSE)" : "1x (NORMAL)");
        TurretRatioModel model = robot.cfg.buildTurretRatioModel();
        BallisticsSolver.AimSolution aim = robot.getLatestAimSolution();

        telemetry.addData("PAGE (Back=Next)", page.title);
        telemetry.addData("Step (LB) | Save (Y)", "%s | %s", tierStr, saveNotice);
        telemetry.addData("Robot Pose", String.format(Locale.US, "X=%.2fm Y=%.2fm H=%.1f deg | Omega=%.1f deg/s",
                robot.localization.getXM(), robot.localization.getYM(),
                robot.localization.getHeadingDeg(), robot.localization.getOmegaDegPerSec()));
        telemetry.addData("Turret Live", String.format(Locale.US, "Ticks=%d | Angle=%.1f deg | World=%.1f deg | Tgt=%.1f",
                robot.turret.getRawTicks(), robot.turret.getCurrentAngleDeg(),
                robot.turret.getWorldAngleDeg(), aim.worldAimAngleDeg));

        if (page == Page.RATIO_AND_GYRO_CAL) {
            String[] names = {"MotorPreset", "ExternalRatio", "DirectTicks/Deg", "MotorReversed", "EncoderSign", "MountOffsetDeg"};
            telemetry.addData("Selected [DPad L/R]", "%s (Use DPad U/D to edit)", names[paramIndex]);
            telemetry.addData("Ratio Config", String.format(Locale.US, "Mode=%s | Preset=%s | Ext=%.3f:1 | Eff=%.4f t/deg (%.1f t/rev)",
                    model.getMode().name(), robot.cfg.turretMotorPreset.getLabel(),
                    robot.cfg.turretExternalRatio, model.getEffectiveTicksPerDegree(),
                    model.getEffectiveTicksPerRevolution()));
            telemetry.addData("Polarity & Mount", "MotorRev=%b | EncSign=%+d | MountOffset=%.1f deg",
                    robot.cfg.turretMotorReversed, robot.cfg.turretEncoderSign, robot.cfg.turretMountOffsetDeg);
            telemetry.addData("Cal Status", calStatus);
            telemetry.addLine("Triggers=Jog Turret | A=Pinpoint Gyro Auto-Cal | X=Fixed Angle Cal (" + (int) refCalAngleDeg + " deg) | Start+X=Zero");
        } else if (page == Page.BASKET_TRIANGULATOR) {
            String[] names = {"basketX_m", "basketY_m", "basketZ_m", "QuickDist_m", "Alliance"};
            telemetry.addData("Selected [DPad L/R]", "%s (Use DPad U/D to edit)", names[paramIndex]);
            telemetry.addData("Basket Target", String.format(Locale.US, "%s | X=%.3fm Y=%.3fm Z=%.2fm | Dist=%.2fm",
                    robot.cfg.isRedAlliance ? "RED" : "BLUE",
                    robot.cfg.basketX_m, robot.cfg.basketY_m, robot.cfg.basketZ_m, aim.rawDistanceM));
            telemetry.addData("Triangulation", robot.localization.getLastTriangulationStatus());
            telemetry.addData("Quick Set Dist", "%.2fm (Press B to place basket along current turret aim)", quickSetDistM);
            telemetry.addLine("Triggers=Jog Turret | A=Record Ray 1 | X=Record Ray 2 & Triangulate | B=Set Along Aim");
        } else if (page == Page.LOCK_PIDF_AND_FF) {
            String[] names = {"kP", "kD", "kV (Omega FF)", "kS", "kI", "Ticks/Deg (Fine)", "MountOffset", "SoftLimit +/-deg"};
            telemetry.addData("Selected [DPad L/R]", "%s (Use DPad U/D to edit)", names[paramIndex]);
            telemetry.addData("PIDF + FF", String.format(Locale.US, "kP=%.3f kI=%.3f kD=%.4f kV=%.4f kS=%.2f | TPD=%.4f",
                    robot.cfg.turretKp, robot.cfg.turretKi, robot.cfg.turretKd,
                    robot.cfg.turretKv, robot.cfg.turretKs, model.getEffectiveTicksPerDegree()));
            telemetry.addData("Tracking Error", String.format(Locale.US, "CurErr=%.2f deg | PeakErr=%.2f deg | Locked=%s | Volts=%.2fV",
                    robot.turret.getErrorDeg(), peakLockErrorDeg,
                    robot.turret.isLockedOnTarget(), robot.turret.getLastCommandVolts()));
            telemetry.addData("Options", "SOTM(X)=%b | Continuous(B)=%b | Limits=[%.0f, %.0f] | Mount=%.1f",
                    robot.cfg.shootOnTheMoveEnabled, robot.cfg.turretContinuousRotation,
                    robot.cfg.turretMinAngleDeg, robot.cfg.turretMaxAngleDeg, robot.cfg.turretMountOffsetDeg);
            telemetry.addLine("Drive & Spin Robot! A=Reset Peak Err | X=Toggle SOTM | B=Toggle Continuous");
        } else {
            telemetry.addData("Storage Path", TuningStorage.getLastStoragePath());
            telemetry.addData("Summary", String.format(Locale.US, "TPD=%.4f | Basket=(%.2f,%.2f) | kP=%.3f kD=%.4f kV=%.4f",
                    model.getEffectiveTicksPerDegree(), robot.cfg.basketX_m, robot.cfg.basketY_m,
                    robot.cfg.turretKp, robot.cfg.turretKd, robot.cfg.turretKv));
            telemetry.addLine("Press Y to Save & Export Java Snippet to RobotLog/Stdout | A=Reset Turret Gains");
        }
        telemetry.update();
    }
}
