package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.TuningStorage;
import org.firstinspires.ftc.teamcode.math.MathUtil;
import org.firstinspires.ftc.teamcode.subsystems.LiftAndSortSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotSuperstructure;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.GamepadEx;

import java.util.Locale;

/**
 * All-in-one Tuner & Diagnostic OpMode for:
 * 1) Servos & Sorting Gate (straddling simulator's 0.65 sorting threshold)
 * 2) Lift PID + Gravity Feedforward (kG) + 600mm soft limit + Analog lift_encoder
 * 3) Live Sensor Inspector (beam_break, distance, color HSV, lift_encoder, pinpoint)
 * 4) Drivetrain Wheel Inversion & Pinpoint Pod Direction/Offset Verifier
 */
@TeleOp(name = "4. TUNER: Drivetrain, Servos, Lift & Sensors", group = "B_Tuners")
public class MechanismAndSensorTuner extends LinearOpMode {

    private enum Page {
        SERVOS_AND_GATE("1/4: Servos & Sorting Gate (0.65 thresh)"),
        LIFT_AND_ANALOG("2/4: Lift PID/kG & Analog Encoder"),
        SENSOR_INSPECTOR("3/4: Live Sensor Inspector"),
        DRIVE_AND_PINPOINT("4/4: Wheels & Pinpoint Config");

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

    private Page page = Page.SERVOS_AND_GATE;
    private int cursor = 0;
    private int wheelTestIdx = 0;
    private boolean wasJoggingLift = false;
    private String notice = "";

    @Override
    public void runOpMode() {
        robot = new RobotSuperstructure(hardwareMap);
        robot.init(false);
        robot.turret.setMode(TurretSubsystem.Mode.DISABLED_COAST);
        robot.setAutoAimFlywheelAndHood(false);

        gp1 = new GamepadEx(gamepad1);

        waitForStart();
        if (isStopRequested()) {
            return;
        }
        robot.start();

        while (opModeIsActive()) {
            gp1.update();

            if (gp1.wasJustPressed(GamepadEx.Button.BACK)) {
                page = page.next();
                cursor = 0;
            }
            if (gp1.wasJustPressed(GamepadEx.Button.Y)) {
                boolean ok = TuningStorage.save(hardwareMap);
                notice = ok ? "Saved all settings to disk!" : "Saved in memory!";
            }

            if (page != Page.DRIVE_AND_PINPOINT) {
                robot.drive.driveFieldCentric(-gp1.leftY(), -gp1.leftX(), -gp1.rightX(), true, false);
            }

            switch (page) {
                case SERVOS_AND_GATE:
                    handleServosPage();
                    break;
                case LIFT_AND_ANALOG:
                    handleLiftPage();
                    break;
                case SENSOR_INSPECTOR:
                    handleSensorPage();
                    break;
                case DRIVE_AND_PINPOINT:
                    handleDrivePinpointPage();
                    break;
            }

            robot.update();
            renderTelemetry();
        }

        robot.stopAll();
    }

    private void handleServosPage() {
        if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
            cursor = (cursor + 1) % 6;
        } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
            cursor = (cursor + 5) % 6;
        }

        int dir = gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP) ? 1
                : (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN) ? -1 : 0);
        if (dir != 0) {
            double step = 0.02;
            switch (cursor) {
                case 0:
                    robot.cfg.gateRouteAPos = MathUtil.clamp(robot.cfg.gateRouteAPos + dir * step, 0.0, 1.0);
                    if (robot.cfg.routeAIsShooter) robot.lift.routeToShooter(); else robot.lift.routeToLift();
                    break;
                case 1:
                    robot.cfg.gateRouteBPos = MathUtil.clamp(robot.cfg.gateRouteBPos + dir * step, 0.0, 1.0);
                    if (robot.cfg.routeAIsShooter) robot.lift.routeToLift(); else robot.lift.routeToShooter();
                    break;
                case 2:
                    robot.cfg.releaseClosedPos = MathUtil.clamp(robot.cfg.releaseClosedPos + dir * step, 0.0, 1.0);
                    robot.lift.setReleaseOpen(false);
                    break;
                case 3:
                    robot.cfg.releaseOpenPos = MathUtil.clamp(robot.cfg.releaseOpenPos + dir * step, 0.0, 1.0);
                    robot.lift.setReleaseOpen(true);
                    break;
                case 4:
                    robot.cfg.hoodMinPos = MathUtil.clamp(robot.cfg.hoodMinPos + dir * step, 0.0, 0.8);
                    robot.shooter.setShotParameters(0.0, robot.cfg.hoodMinPos);
                    break;
                case 5:
                    robot.cfg.hoodMaxPos = MathUtil.clamp(robot.cfg.hoodMaxPos + dir * step, 0.2, 1.0);
                    robot.shooter.setShotParameters(0.0, robot.cfg.hoodMaxPos);
                    break;
            }
        }

        if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            robot.lift.routeToShooter();
            notice = "Gate -> SHOOTER (" + robot.cfg.getGateShooterPos() + ")";
        } else if (gp1.wasJustPressed(GamepadEx.Button.X)) {
            robot.lift.routeToLift();
            notice = "Gate -> LIFT (" + robot.cfg.getGateLiftPos() + ")";
        } else if (gp1.wasJustPressed(GamepadEx.Button.B)) {
            robot.cfg.routeAIsShooter = !robot.cfg.routeAIsShooter;
            notice = "routeAIsShooter = " + robot.cfg.routeAIsShooter;
        }
    }

    private void handleLiftPage() {
        double jog = gp1.rightTrigger() - gp1.leftTrigger();
        if (Math.abs(jog) > 0.05) {
            robot.lift.setManualJogVolts(jog * 7.5);
            wasJoggingLift = true;
        } else {
            if (wasJoggingLift) {
                robot.lift.holdCurrentHeight();
                wasJoggingLift = false;
            }
            if (gp1.wasJustPressed(GamepadEx.Button.A)) {
                robot.lift.cycleNextPreset();
            }
        }

        if (gp1.wasJustPressed(GamepadEx.Button.X)) {
            robot.lift.zeroLiftAtBottom();
            notice = "Zeroed lift at 0 mm!";
        }
        if (gp1.wasJustPressed(GamepadEx.Button.B)) {
            robot.cfg.useAnalogLiftEncoder = !robot.cfg.useAnalogLiftEncoder;
            notice = "useAnalogLiftEncoder = " + robot.cfg.useAnalogLiftEncoder;
        }

        if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
            cursor = (cursor + 1) % 4;
        } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
            cursor = (cursor + 3) % 4;
        }

        int dir = gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_UP) ? 1
                : (gp1.wasPressedOrRepeated(GamepadEx.Button.DPAD_DOWN) ? -1 : 0);
        if (dir != 0) {
            switch (cursor) {
                case 0:
                    robot.cfg.liftKg = MathUtil.clamp(robot.cfg.liftKg + dir * 0.05, 0.0, 5.0);
                    break;
                case 1:
                    robot.cfg.liftKp = MathUtil.clamp(robot.cfg.liftKp + dir * 0.005, 0.0, 0.5);
                    break;
                case 2:
                    robot.cfg.liftKd = MathUtil.clamp(robot.cfg.liftKd + dir * 0.0005, 0.0, 0.05);
                    break;
                case 3:
                    robot.cfg.liftTicksPerMm = MathUtil.clamp(robot.cfg.liftTicksPerMm + dir * 0.1, 0.2, 50.0);
                    break;
            }
        }
    }

    private void handleSensorPage() {
        if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            if (robot.intake.getMode() == org.firstinspires.ftc.teamcode.subsystems.IntakeAndFeederSubsystem.Mode.COLLECT) {
                robot.intake.setMode(org.firstinspires.ftc.teamcode.subsystems.IntakeAndFeederSubsystem.Mode.IDLE);
            } else {
                robot.intake.setMode(org.firstinspires.ftc.teamcode.subsystems.IntakeAndFeederSubsystem.Mode.COLLECT);
            }
        }
        if (gp1.wasJustPressed(GamepadEx.Button.X)) {
            robot.cfg.beamBreakActiveLow = !robot.cfg.beamBreakActiveLow;
        }
    }

    private void handleDrivePinpointPage() {
        if (gp1.wasJustPressed(GamepadEx.Button.DPAD_RIGHT)) {
            wheelTestIdx = (wheelTestIdx + 1) % 4;
        } else if (gp1.wasJustPressed(GamepadEx.Button.DPAD_LEFT)) {
            wheelTestIdx = (wheelTestIdx + 3) % 4;
        }

        if (gp1.rightTrigger() > 0.15) {
            robot.drive.testSingleWheel(wheelTestIdx, gp1.rightTrigger() * 0.5);
        } else {
            robot.drive.driveFieldCentric(-gp1.leftY(), -gp1.leftX(), -gp1.rightX(), true, false);
        }

        if (gp1.wasJustPressed(GamepadEx.Button.A)) {
            switch (wheelTestIdx) {
                case 0: robot.cfg.invertFL = !robot.cfg.invertFL; break;
                case 1: robot.cfg.invertFR = !robot.cfg.invertFR; break;
                case 2: robot.cfg.invertBL = !robot.cfg.invertBL; break;
                case 3: robot.cfg.invertBR = !robot.cfg.invertBR; break;
            }
            robot.hw.applyMotorConfigurations(robot.cfg);
        }
        if (gp1.wasJustPressed(GamepadEx.Button.X)) {
            robot.cfg.configurePinpointOnInit = !robot.cfg.configurePinpointOnInit;
            if (robot.cfg.configurePinpointOnInit) {
                robot.localization.applyPinpointHardwareConfigNow();
            }
        }
        if (gp1.wasJustPressed(GamepadEx.Button.B)) {
            robot.cfg.pinpointUseSwingarmPod = !robot.cfg.pinpointUseSwingarmPod;
            robot.localization.applyPinpointHardwareConfigNow();
        }
    }

    private void renderTelemetry() {
        telemetry.addData("PAGE (Back=Next | Y=Save)", "%s | %s", page.title, notice);

        if (page == Page.SERVOS_AND_GATE) {
            String[] names = {"gateRouteAPos", "gateRouteBPos", "releaseClosed", "releaseOpen", "hoodMin", "hoodMax"};
            telemetry.addData("Selected [DPad L/R]", "%s (DPad U/D adjusts)", names[cursor]);
            telemetry.addData("Gate (thresh 0.65)", String.format(Locale.US, "RouteA=%.2f RouteB=%.2f | RouteA=Shooter(%b) | Active=%s",
                    robot.cfg.gateRouteAPos, robot.cfg.gateRouteBPos,
                    robot.cfg.routeAIsShooter, robot.lift.isGateToShooterActive() ? "SHOOTER" : "LIFT"));
            telemetry.addData("Release & Hood", String.format(Locale.US, "Rel[Closed=%.2f, Open=%.2f] | Hood[%.2f..%.2f]",
                    robot.cfg.releaseClosedPos, robot.cfg.releaseOpenPos,
                    robot.cfg.hoodMinPos, robot.cfg.hoodMaxPos));
            telemetry.addLine("A=Test Shooter Route | X=Test Lift Route | B=Swap Route A/B");
        } else if (page == Page.LIFT_AND_ANALOG) {
            String[] names = {"liftKg (V)", "liftKp", "liftKd", "liftTicksPerMm"};
            telemetry.addData("Selected [DPad L/R]", "%s (DPad U/D adjusts)", names[cursor]);
            telemetry.addData("Lift Height", String.format(Locale.US, "Motor=%.1fmm | Analog=%.1fmm (%.2fV) | Tgt=%.1fmm | Preset=%s",
                    robot.lift.getMotorHeightMm(), robot.lift.getAnalogHeightMm(),
                    robot.lift.getAnalogVoltage(), robot.lift.getTargetHeightMm(),
                    robot.lift.getCurrentPreset().name()));
            telemetry.addData("Lift Gains", String.format(Locale.US, "kG=%.2f kP=%.3f kD=%.4f | ticks/mm=%.3f | UseAnalog(B)=%b",
                    robot.cfg.liftKg, robot.cfg.liftKp, robot.cfg.liftKd,
                    robot.cfg.liftTicksPerMm, robot.cfg.useAnalogLiftEncoder));
            telemetry.addLine("RT/LT=Jog Lift | A=Next Preset | X=Zero at Bottom | B=Toggle Analog");
        } else if (page == Page.SENSOR_INSPECTOR) {
            telemetry.addData("BeamBreak (X invert)", "Triggered=%b (activeLow=%b)",
                    robot.intake.isBeamBreakTriggered(), robot.cfg.beamBreakActiveLow);
            telemetry.addData("Distance", "%.1f mm (BallAtSensor=%b, Count=%d)",
                    robot.intake.getDistanceMm(), robot.intake.isBallAtSensor(),
                    robot.intake.getEstimatedBallCount());
            telemetry.addData("Color (HSV)", String.format(Locale.US, "%s | RGB=(%.2f,%.2f,%.2f) | HSV=(%.0f,%.2f,%.2f)",
                    robot.intake.getDetectedColor().name(),
                    robot.intake.getLastRed(), robot.intake.getLastGreen(), robot.intake.getLastBlue(),
                    robot.intake.getHueDeg(), robot.intake.getSaturation(), robot.intake.getValue()));
            telemetry.addData("Lift Analog", "%.3f V (%.1f mm)",
                    robot.lift.getAnalogVoltage(), robot.lift.getAnalogHeightMm());
            telemetry.addData("Pinpoint", "%s | X=%.3fm Y=%.3fm H=%.1f deg",
                    robot.localization.getPinpointStatusString(),
                    robot.localization.getXM(), robot.localization.getYM(),
                    robot.localization.getHeadingDeg());
            telemetry.addLine("A=Toggle Intake Collect to test ball sensors live!");
        } else {
            String[] wNames = {"frontLeftMotor", "frontRightMotor", "backLeftMotor", "backRightMotor"};
            telemetry.addData("Wheel [DPad L/R]", "%s (Hold RT to spin forward! Press A to invert)", wNames[wheelTestIdx]);
            telemetry.addData("Inversions", "FL=%b FR=%b BL=%b BR=%b",
                    robot.cfg.invertFL, robot.cfg.invertFR, robot.cfg.invertBL, robot.cfg.invertBR);
            telemetry.addData("Pinpoint Config", "ApplyOnInit(X)=%b | Pod(B)=%s | Status=%s",
                    robot.cfg.configurePinpointOnInit,
                    robot.cfg.pinpointUseSwingarmPod ? "SWINGARM" : "4_BAR",
                    robot.localization.getPinpointStatusString());
            telemetry.addLine("Drive with LStick/RStickX | RT=Pulse Selected Wheel | A=Flip Inversion");
        }
        telemetry.update();
    }
}
