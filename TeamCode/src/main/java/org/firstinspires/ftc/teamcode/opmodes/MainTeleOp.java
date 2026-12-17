package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.TuningStorage;
import org.firstinspires.ftc.teamcode.math.BallisticsSolver;
import org.firstinspires.ftc.teamcode.subsystems.IntakeAndFeederSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LiftAndSortSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotSuperstructure;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.GamepadEx;

import java.util.Locale;

/**
 * Primary Competition TeleOp (works seamlessly with 1 gamepad OR 2 gamepads).
 * Features:
 * - Field-centric Mecanum driving with independent perspective reset + precision slow mode
 * - Continuous Turret Basket-Lock with Shoot-On-The-Move (SOTM) virtual target lead
 * - PCHIP-interpolated Flywheel velocity + Hood servo angle from distance
 * - Smart firing interlock (waits for turret lock & flywheel recovery between balls)
 * - Sorting Gate (0.65 threshold) + Lift preset cycling & Release control
 */
@TeleOp(name = "1. MAIN TELEOP - Auto Turret & Shooter", group = "A_Competition")
public class MainTeleOp extends LinearOpMode {

    private RobotSuperstructure robot;
    private GamepadEx gp1;
    private GamepadEx gp2;

    private boolean fieldRelativeDrive = true;
    private boolean basketLockEnabled = true;
    private boolean wasJoggingLiftGp2 = false;

    @Override
    public void runOpMode() {
        robot = new RobotSuperstructure(hardwareMap);
        robot.init(false);
        robot.turret.setMode(TurretSubsystem.Mode.BASKET_LOCK);
        robot.setShooterArmed(false);
        robot.setAutoAimFlywheelAndHood(true);

        gp1 = new GamepadEx(gamepad1);
        gp2 = new GamepadEx(gamepad2);

        while (opModeInInit()) {
            gp1.update();
            gp2.update();
            robot.updateSensorsOnly();

            if (gp1.wasJustPressed(GamepadEx.Button.A)) {
                robot.cfg.isRedAlliance = !robot.cfg.isRedAlliance;
                robot.cfg.syncActiveBasketWithAlliance();
                TuningStorage.save(hardwareMap);
            }
            if (gp1.wasJustPressed(GamepadEx.Button.X)) {
                robot.drive.setHeadingHoldEnabled(!robot.drive.isHeadingHoldEnabled());
            }

            telemetry.addLine("=== MAIN TELEOP READY ===");
            telemetry.addData("Alliance (A toggle)", robot.cfg.isRedAlliance ? "RED" : "BLUE");
            telemetry.addData("Pinpoint Pose", String.format(Locale.US, "X=%.2fm Y=%.2fm H=%.1f deg | Vbat=%.2fV",
                    robot.localization.getXM(), robot.localization.getYM(),
                    robot.localization.getHeadingDeg(), robot.hw.getBatteryVoltage()));
            telemetry.addData("Basket XY", String.format(Locale.US, "(%.2f, %.2f)m",
                    robot.cfg.basketX_m, robot.cfg.basketY_m));
            telemetry.addData("Turret Ratio (t/deg)", String.format(Locale.US, "%.4f (%s)",
                    robot.cfg.buildTurretRatioModel().getEffectiveTicksPerDegree(),
                    robot.cfg.turretRatioMode.name()));
            telemetry.addData("Heading Hold (X toggle)", robot.drive.isHeadingHoldEnabled());
            telemetry.addData("Missing Devices", robot.hw.getMissingDevices().isEmpty()
                    ? "NONE (All 16 OK)" : robot.hw.getMissingDevices().toString());
            telemetry.update();
        }

        waitForStart();
        if (isStopRequested()) {
            return;
        }
        robot.start();

        while (opModeIsActive()) {
            gp1.update();
            gp2.update();

            // 1. Drivetrain Controls
            boolean precisionMode = gp1.leftTrigger() > 0.25;
            if (gp1.isDown(GamepadEx.Button.START) && gp1.wasJustPressed(GamepadEx.Button.BACK)) {
                robot.drive.resetDriverHeadingZero();
            } else if (gp1.wasJustPressed(GamepadEx.Button.LEFT_STICK_BTN)) {
                fieldRelativeDrive = !fieldRelativeDrive;
            }
            robot.drive.driveFieldCentric(
                    -gp1.leftY(),
                    -gp1.leftX(),
                    -gp1.rightX(),
                    fieldRelativeDrive,
                    precisionMode);

            // 2. Quick Basket / Alliance Helpers
            if (gp1.isDown(GamepadEx.Button.START) && gp1.wasJustPressed(GamepadEx.Button.X)) {
                robot.localization.setBasketAlongCurrentAim(robot.turret.getWorldAngleRad(), 2.0);
                TuningStorage.save(hardwareMap);
            }

            // 3. Turret Lock Toggle & Manual Offset
            if (gp1.wasJustPressed(GamepadEx.Button.X) && !gp1.isDown(GamepadEx.Button.START)) {
                basketLockEnabled = !basketLockEnabled;
                robot.turret.setMode(basketLockEnabled
                        ? TurretSubsystem.Mode.BASKET_LOCK
                        : TurretSubsystem.Mode.ROBOT_RELATIVE_ANGLE);
                if (!basketLockEnabled) {
                    robot.turret.setRobotRelativeTargetDeg(0.0);
                }
            }

            // 4. Shooter Arm & Smart Fire
            if (gp1.wasJustPressed(GamepadEx.Button.RIGHT_BUMPER)
                    || gp2.wasJustPressed(GamepadEx.Button.RIGHT_BUMPER)) {
                robot.setShooterArmed(!robot.isShooterArmed());
            }

            boolean wantsShoot = gp1.rightTrigger() > 0.35 || gp2.rightTrigger() > 0.35;
            boolean forceShoot = gp1.isDown(GamepadEx.Button.LEFT_BUMPER)
                    || gp2.isDown(GamepadEx.Button.LEFT_BUMPER);
            robot.setShootRequested(wantsShoot, forceShoot);

            // 5. Intake Collect / Eject
            if (!wantsShoot) {
                if (gp1.isDown(GamepadEx.Button.B) || gp2.isDown(GamepadEx.Button.B)) {
                    robot.intake.setMode(IntakeAndFeederSubsystem.Mode.EJECT_REVERSE);
                } else if (gp1.wasJustPressed(GamepadEx.Button.A) || gp2.wasJustPressed(GamepadEx.Button.A)) {
                    if (robot.intake.getMode() == IntakeAndFeederSubsystem.Mode.COLLECT) {
                        robot.intake.setMode(IntakeAndFeederSubsystem.Mode.IDLE);
                    } else {
                        robot.intake.setMode(IntakeAndFeederSubsystem.Mode.COLLECT);
                    }
                } else if (robot.intake.getMode() == IntakeAndFeederSubsystem.Mode.EJECT_REVERSE) {
                    robot.intake.setMode(IntakeAndFeederSubsystem.Mode.IDLE);
                }
            }

            // 6. Lift Presets, Gate Sorting Mode & Release Servo
            if (gp1.wasJustPressed(GamepadEx.Button.Y) || gp2.wasJustPressed(GamepadEx.Button.Y)) {
                robot.lift.cycleNextPreset();
            }
            if ((gp1.wasJustPressed(GamepadEx.Button.BACK) && !gp1.isDown(GamepadEx.Button.START))
                    || gp2.wasJustPressed(GamepadEx.Button.BACK)) {
                LiftAndSortSubsystem.GateMode gm = robot.lift.getGateMode();
                if (gm == LiftAndSortSubsystem.GateMode.ROUTE_SHOOTER) {
                    robot.lift.setGateMode(LiftAndSortSubsystem.GateMode.ROUTE_LIFT);
                } else if (gm == LiftAndSortSubsystem.GateMode.ROUTE_LIFT) {
                    robot.lift.setGateMode(LiftAndSortSubsystem.GateMode.AUTO_COLOR_SORT);
                } else {
                    robot.lift.setGateMode(LiftAndSortSubsystem.GateMode.ROUTE_SHOOTER);
                }
            }
            if (gp1.wasJustPressed(GamepadEx.Button.RIGHT_STICK_BTN)
                    || gp2.wasJustPressed(GamepadEx.Button.X)) {
                robot.lift.toggleRelease();
            }

            // Optional Gamepad2 manual lift jog on right stick Y (with clean hold on release)
            if (Math.abs(gp2.rightY()) > 0.15) {
                robot.lift.setManualJogVolts(-gp2.rightY() * 7.5);
                wasJoggingLiftGp2 = true;
            } else if (wasJoggingLiftGp2) {
                robot.lift.holdCurrentHeight();
                wasJoggingLiftGp2 = false;
            }

            // 7. Live Trims (D-Pad)
            if (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP)) {
                robot.shooter.addVelocityTrim(25.0);
            }
            if (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN)) {
                robot.shooter.addVelocityTrim(-25.0);
            }
            if (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_RIGHT)) {
                if (gp1.isDown(GamepadEx.Button.LEFT_BUMPER)) {
                    robot.turret.addTrimDeg(-0.5);
                } else {
                    robot.shooter.addHoodTrim(0.01);
                }
            }
            if (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_LEFT)) {
                if (gp1.isDown(GamepadEx.Button.LEFT_BUMPER)) {
                    robot.turret.addTrimDeg(0.5);
                } else {
                    robot.shooter.addHoodTrim(-0.01);
                }
            }

            // 8. Run Full Robot Superstructure Update
            robot.update();

            // 9. Competition HUD Telemetry
            BallisticsSolver.AimSolution aim = robot.getLatestAimSolution();
            telemetry.addData("Status", String.format(Locale.US, "Hz: %.0f | Vbat: %.2fV | Drive: %s",
                    robot.getLoopHz(), robot.hw.getBatteryVoltage(),
                    fieldRelativeDrive ? "FIELD" : "ROBOT"));
            telemetry.addData("Pose", String.format(Locale.US, "X=%.2fm Y=%.2fm H=%.1f deg | Dist=%.2fm (eff %.2fm)",
                    robot.localization.getXM(), robot.localization.getYM(),
                    robot.localization.getHeadingDeg(), aim.rawDistanceM, aim.effectiveDistanceM));
            telemetry.addData("Turret", String.format(Locale.US, "%s | Cur=%.1f Tgt=%.1f Err=%.1f | LOCK=%s | Trim=%.1f",
                    robot.turret.getMode().name(),
                    robot.turret.getCurrentAngleDeg(), robot.turret.getTargetAngleDeg(),
                    robot.turret.getErrorDeg(),
                    robot.turret.isLockedOnTarget() ? "YES" : "NO",
                    robot.turret.getTrimDeg()));
            telemetry.addData("Shooter", String.format(Locale.US, "Arm=%s | FW=%.0f/%.0f (trim %.0f) | Hood=%.3f (trim %.3f) | RDY=%s",
                    robot.isShooterArmed() ? "ON" : "OFF",
                    robot.shooter.getCurrentVelocityTicksPerSec(),
                    robot.shooter.getTargetVelocityTicksPerSec(),
                    robot.shooter.getVelocityTrimTicksPerSec(),
                    robot.shooter.getTargetHoodPos(),
                    robot.shooter.getHoodTrim(),
                    robot.shooter.isReadyToShoot() ? "YES" : "NO"));
            telemetry.addData("Intake/Sort", String.format(Locale.US, "%s | Balls=%d | Color=%s | Gate=%s (%s) | Lift=%.0fmm | Rel=%s",
                    robot.intake.getMode().name(),
                    robot.intake.getEstimatedBallCount(),
                    robot.intake.getDetectedColor().name(),
                    robot.lift.getGateMode().name(),
                    robot.lift.isGateToShooterActive() ? "SHOOT" : "LIFT",
                    robot.lift.getHeightMm(),
                    robot.lift.isReleaseOpen() ? "OPEN" : "CLOSED"));
            telemetry.addLine("Controls: LStick=Drive RStickX=Turn | RT=Shoot RB=PreArm A=Intake B=Eject X=Lock Y=Lift DPad=Trims");
            telemetry.update();
        }

        robot.stopAll();
    }
}
