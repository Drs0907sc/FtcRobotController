package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.LiftAndSortSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotSuperstructure;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Fluent Java DSL for composing multi-step autonomous routines, plus 3 ready-to-run
 * preset strategies (Multi-Cycle Shoot, Hybrid Shoot+Lift, Safe Preload+Park)
 * with Red/Blue Y-mirroring and speed scaling.
 */
public class AutoRoutineBuilder {

    private final List<AutoAction> actions = new ArrayList<AutoAction>();
    private boolean mirrorY = false;
    private double speedScale = 1.0;

    private double startXM = 0.0;
    private double startYM = 0.0;
    private double startHeadingDeg = 0.0;
    private boolean hasStartPose = false;

    public AutoRoutineBuilder() {
    }

    public AutoRoutineBuilder setMirrorY(boolean mirrorY) {
        this.mirrorY = mirrorY;
        return this;
    }

    public AutoRoutineBuilder setSpeedScale(double speedScale) {
        this.speedScale = Math.max(0.25, Math.min(1.0, speedScale));
        return this;
    }

    public AutoRoutineBuilder setStartPose(double xM, double yM, double headingDeg) {
        this.startXM = xM;
        this.startYM = mirrorY ? -yM : yM;
        this.startHeadingDeg = mirrorY ? -headingDeg : headingDeg;
        this.hasStartPose = true;
        return this;
    }

    public AutoRoutineBuilder waitSeconds(double sec) {
        if (sec > 0.01) {
            actions.add(new AutoActions.WaitAction(sec));
        }
        return this;
    }

    public AutoRoutineBuilder preArmShooter(final boolean armed) {
        actions.add(new AutoAction() {
            @Override
            public void start(RobotSuperstructure robot) {
                robot.turret.setMode(TurretSubsystem.Mode.BASKET_LOCK);
                robot.setAutoAimFlywheelAndHood(true);
                robot.setShooterArmed(armed);
            }

            @Override
            public boolean update(RobotSuperstructure robot, double dtSec) {
                return true;
            }

            @Override
            public void stop(RobotSuperstructure robot) {
            }

            @Override
            public String getName() {
                return "PreArm(" + armed + ")";
            }
        });
        return this;
    }

    public AutoRoutineBuilder driveTo(double xM, double yM, double headingDeg,
                                      double maxSpeed, double timeoutSec) {
        double y = mirrorY ? -yM : yM;
        double h = mirrorY ? -headingDeg : headingDeg;
        actions.add(new AutoActions.DriveToPoseAction(
                xM, y, h, maxSpeed * speedScale, 0.045, 2.5, timeoutSec));
        return this;
    }

    public AutoRoutineBuilder followCurve(List<AutoWaypoint> wps, double timeoutSec) {
        actions.add(new AutoActions.FollowCurveAction(transformWaypoints(wps), 0.045, 2.5, timeoutSec));
        return this;
    }

    public AutoRoutineBuilder driveAndIntake(List<AutoWaypoint> wps, double timeoutSec) {
        actions.add(new AutoActions.DriveAndIntakeAction(transformWaypoints(wps), timeoutSec));
        return this;
    }

    public AutoRoutineBuilder shootBurst(double fireDurationSec, double maxTimeoutSec, boolean keepArmedAfter) {
        actions.add(new AutoActions.ShootBurstAction(fireDurationSec, maxTimeoutSec, keepArmedAfter));
        return this;
    }

    public AutoRoutineBuilder shootOnTheMove(List<AutoWaypoint> wps, double timeoutSec) {
        actions.add(new AutoActions.ShootOnTheMoveCurveAction(transformWaypoints(wps), timeoutSec));
        return this;
    }

    public AutoRoutineBuilder setGateMode(LiftAndSortSubsystem.GateMode mode) {
        actions.add(new AutoActions.SetGateModeAction(mode));
        return this;
    }

    public AutoRoutineBuilder liftScoreAndStow(double liftHeightMm, double releaseOpenSec, double timeoutSec) {
        actions.add(new AutoActions.LiftScoreAndStowAction(liftHeightMm, releaseOpenSec, timeoutSec));
        return this;
    }

    public AutoRoutineBuilder addAction(AutoAction action) {
        if (action != null) {
            actions.add(action);
        }
        return this;
    }

    public AutoActions.SequentialAction build() {
        return new AutoActions.SequentialAction(actions);
    }

    public boolean hasStartPose() {
        return hasStartPose;
    }

    public double getStartXM() { return startXM; }
    public double getStartYM() { return startYM; }
    public double getStartHeadingDeg() { return startHeadingDeg; }

    private List<AutoWaypoint> transformWaypoints(List<AutoWaypoint> input) {
        List<AutoWaypoint> out = new ArrayList<AutoWaypoint>();
        if (input != null) {
            for (AutoWaypoint wp : input) {
                AutoWaypoint w = mirrorY ? wp.mirrorAllianceY() : wp;
                out.add(w.withSpeedScale(speedScale));
            }
        }
        return out;
    }

    /**
     * Preset 1: Aggressive Multi-Cycle Shoot (Preload burst -> 2 intake sweeps + burst cycles -> Park).
     */
    public static AutoActions.SequentialAction buildPresetAggressiveMultiCycle(
            RobotConfig cfg, boolean mirrorY, double speedScale, double startDelaySec) {
        double sx = cfg.startX_m;
        double sy = cfg.startY_m;
        return new AutoRoutineBuilder()
                .setMirrorY(mirrorY)
                .setSpeedScale(speedScale)
                .waitSeconds(startDelaySec)
                .setGateMode(LiftAndSortSubsystem.GateMode.ROUTE_SHOOTER)
                .preArmShooter(true)
                .driveTo(sx + 0.65, sy, 0.0, 0.78, 2.2)
                .shootBurst(1.6, 2.8, true)
                .driveAndIntake(Arrays.asList(
                        AutoWaypoint.passThrough(sx + 1.15, sy - 0.30, -18.0, 0.72, 0.28),
                        AutoWaypoint.stopAt(sx + 1.50, sy - 0.45, -25.0, 0.58)
                ), 3.2)
                .shootOnTheMove(Arrays.asList(
                        AutoWaypoint.passThrough(sx + 1.10, sy - 0.15, -10.0, 0.65, 0.25),
                        AutoWaypoint.stopAt(sx + 0.72, sy, 0.0, 0.68)
                ), 2.8)
                .shootBurst(1.5, 2.6, true)
                .driveAndIntake(Arrays.asList(
                        AutoWaypoint.passThrough(sx + 1.15, sy + 0.28, 15.0, 0.72, 0.28),
                        AutoWaypoint.stopAt(sx + 1.48, sy + 0.42, 22.0, 0.58)
                ), 3.2)
                .driveTo(sx + 0.75, sy + 0.10, 0.0, 0.75, 2.4)
                .shootBurst(1.6, 2.6, false)
                .driveTo(sx + 0.95, sy + 0.25, 0.0, 0.70, 2.0)
                .build();
    }

    /**
     * Preset 2: Hybrid Shoot + Lift (Preload burst -> Auto-Color-Sort intake -> Lift 585mm release -> Park).
     */
    public static AutoActions.SequentialAction buildPresetHybridShootAndLift(
            RobotConfig cfg, boolean mirrorY, double speedScale, double startDelaySec) {
        double sx = cfg.startX_m;
        double sy = cfg.startY_m;
        return new AutoRoutineBuilder()
                .setMirrorY(mirrorY)
                .setSpeedScale(speedScale)
                .waitSeconds(startDelaySec)
                .preArmShooter(true)
                .setGateMode(LiftAndSortSubsystem.GateMode.ROUTE_SHOOTER)
                .driveTo(sx + 0.65, sy, 0.0, 0.75, 2.2)
                .shootBurst(1.7, 2.8, true)
                .setGateMode(LiftAndSortSubsystem.GateMode.AUTO_COLOR_SORT)
                .driveAndIntake(Arrays.asList(
                        AutoWaypoint.passThrough(sx + 1.10, sy - 0.28, -15.0, 0.68, 0.25),
                        AutoWaypoint.stopAt(sx + 1.45, sy - 0.35, -20.0, 0.55)
                ), 3.2)
                .driveTo(sx + 0.80, sy + 0.45, 90.0, 0.70, 2.5)
                .liftScoreAndStow(585.0, 0.55, 3.2)
                .setGateMode(LiftAndSortSubsystem.GateMode.ROUTE_SHOOTER)
                .driveTo(sx + 0.72, sy, 0.0, 0.72, 2.2)
                .shootBurst(1.5, 2.6, false)
                .build();
    }

    /**
     * Preset 3: Safe Preload + Park (reliable baseline for tight alliances).
     */
    public static AutoActions.SequentialAction buildPresetSafePreloadAndPark(
            RobotConfig cfg, boolean mirrorY, double speedScale, double startDelaySec) {
        double sx = cfg.startX_m;
        double sy = cfg.startY_m;
        return new AutoRoutineBuilder()
                .setMirrorY(mirrorY)
                .setSpeedScale(speedScale)
                .waitSeconds(startDelaySec)
                .setGateMode(LiftAndSortSubsystem.GateMode.ROUTE_SHOOTER)
                .preArmShooter(true)
                .driveTo(sx + 0.65, sy, 0.0, 0.68, 2.5)
                .shootBurst(2.2, 3.5, false)
                .driveTo(sx + 0.95, sy + 0.30, 0.0, 0.65, 2.2)
                .build();
    }
}
