package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.subsystems.IntakeAndFeederSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LiftAndSortSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotSuperstructure;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Library of composable autonomous actions for Mecanum driving, curve following,
 * Shoot-On-The-Move, flywheel burst firing, intake sweeping, and lift scoring.
 */
public final class AutoActions {

    private AutoActions() {
    }

    public static class SequentialAction implements AutoAction {
        private final List<AutoAction> actions = new ArrayList<AutoAction>();
        private int index = 0;
        private boolean startedCurrent = false;

        public SequentialAction(List<AutoAction> actions) {
            if (actions != null) {
                this.actions.addAll(actions);
            }
        }

        public SequentialAction(AutoAction... actions) {
            if (actions != null) {
                this.actions.addAll(Arrays.asList(actions));
            }
        }

        @Override
        public void start(RobotSuperstructure robot) {
            index = 0;
            startedCurrent = false;
        }

        @Override
        public boolean update(RobotSuperstructure robot, double dtSec) {
            while (index < actions.size()) {
                AutoAction current = actions.get(index);
                if (!startedCurrent) {
                    current.start(robot);
                    startedCurrent = true;
                }
                if (current.update(robot, dtSec)) {
                    current.stop(robot);
                    index++;
                    startedCurrent = false;
                } else {
                    return false;
                }
            }
            return true;
        }

        @Override
        public void stop(RobotSuperstructure robot) {
            if (index < actions.size() && startedCurrent) {
                actions.get(index).stop(robot);
            }
            startedCurrent = false;
        }

        @Override
        public String getName() {
            return "Seq(" + getProgressString() + ")";
        }

        public String getCurrentActionName() {
            if (index >= actions.size()) {
                return "DONE";
            }
            return actions.get(index).getName();
        }

        public String getProgressString() {
            return (Math.min(index + 1, actions.size())) + "/" + actions.size() + ": " + getCurrentActionName();
        }
    }

    public static class ParallelAction implements AutoAction {
        private final List<AutoAction> actions = new ArrayList<AutoAction>();
        private final boolean[] done;

        public ParallelAction(List<AutoAction> actions) {
            if (actions != null) {
                this.actions.addAll(actions);
            }
            this.done = new boolean[this.actions.size()];
        }

        public ParallelAction(AutoAction... actions) {
            this(actions != null ? Arrays.asList(actions) : Collections.<AutoAction>emptyList());
        }

        @Override
        public void start(RobotSuperstructure robot) {
            for (int i = 0; i < actions.size(); i++) {
                done[i] = false;
                actions.get(i).start(robot);
            }
        }

        @Override
        public boolean update(RobotSuperstructure robot, double dtSec) {
            boolean allDone = true;
            for (int i = 0; i < actions.size(); i++) {
                if (!done[i]) {
                    if (actions.get(i).update(robot, dtSec)) {
                        actions.get(i).stop(robot);
                        done[i] = true;
                    } else {
                        allDone = false;
                    }
                }
            }
            return allDone;
        }

        @Override
        public void stop(RobotSuperstructure robot) {
            for (int i = 0; i < actions.size(); i++) {
                if (!done[i]) {
                    actions.get(i).stop(robot);
                    done[i] = true;
                }
            }
        }

        @Override
        public String getName() {
            return "Parallel(" + actions.size() + ")";
        }
    }

    public static class DeadlineAction implements AutoAction {
        private final AutoAction deadline;
        private final List<AutoAction> helpers = new ArrayList<AutoAction>();
        private final boolean[] helperDone;

        public DeadlineAction(AutoAction deadline, AutoAction... helpers) {
            this.deadline = deadline;
            if (helpers != null) {
                this.helpers.addAll(Arrays.asList(helpers));
            }
            this.helperDone = new boolean[this.helpers.size()];
        }

        @Override
        public void start(RobotSuperstructure robot) {
            deadline.start(robot);
            for (int i = 0; i < helpers.size(); i++) {
                helperDone[i] = false;
                helpers.get(i).start(robot);
            }
        }

        @Override
        public boolean update(RobotSuperstructure robot, double dtSec) {
            boolean dDone = deadline.update(robot, dtSec);
            for (int i = 0; i < helpers.size(); i++) {
                if (!helperDone[i]) {
                    if (helpers.get(i).update(robot, dtSec)) {
                        helpers.get(i).stop(robot);
                        helperDone[i] = true;
                    }
                }
            }
            if (dDone) {
                stop(robot);
                return true;
            }
            return false;
        }

        @Override
        public void stop(RobotSuperstructure robot) {
            deadline.stop(robot);
            for (int i = 0; i < helpers.size(); i++) {
                if (!helperDone[i]) {
                    helpers.get(i).stop(robot);
                    helperDone[i] = true;
                }
            }
        }

        @Override
        public String getName() {
            return "Deadline(" + deadline.getName() + ")";
        }
    }

    public static class WaitAction implements AutoAction {
        private final double durationSec;
        private double elapsed = 0.0;

        public WaitAction(double durationSec) {
            this.durationSec = Math.max(0.0, durationSec);
        }

        @Override
        public void start(RobotSuperstructure robot) {
            elapsed = 0.0;
        }

        @Override
        public boolean update(RobotSuperstructure robot, double dtSec) {
            elapsed += dtSec;
            return elapsed >= durationSec;
        }

        @Override
        public void stop(RobotSuperstructure robot) {
        }

        @Override
        public String getName() {
            return String.format(Locale.US, "Wait(%.2fs)", durationSec);
        }
    }

    public static class InstantAction implements AutoAction {
        private final String name;
        private final Runnable runnable;

        public InstantAction(String name, Runnable runnable) {
            this.name = name;
            this.runnable = runnable;
        }

        @Override
        public void start(RobotSuperstructure robot) {
            if (runnable != null) {
                runnable.run();
            }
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
            return name;
        }
    }

    public static class FollowCurveAction implements AutoAction {
        private final HolonomicPathFollower follower;
        private final double timeoutSec;
        private final String label;
        private double elapsed = 0.0;

        public FollowCurveAction(List<AutoWaypoint> waypoints,
                                 double posTolM, double headingTolDeg, double timeoutSec) {
            this("Curve(" + (waypoints != null ? waypoints.size() : 0) + " pts)",
                    waypoints, posTolM, headingTolDeg, timeoutSec);
        }

        public FollowCurveAction(String label, List<AutoWaypoint> waypoints,
                                 double posTolM, double headingTolDeg, double timeoutSec) {
            this.label = label;
            this.follower = new HolonomicPathFollower(waypoints, posTolM, headingTolDeg);
            this.timeoutSec = Math.max(0.5, timeoutSec);
        }

        @Override
        public void start(RobotSuperstructure robot) {
            elapsed = 0.0;
            follower.start(robot);
        }

        @Override
        public boolean update(RobotSuperstructure robot, double dtSec) {
            elapsed += dtSec;
            if (elapsed >= timeoutSec) {
                robot.drive.stop();
                return true;
            }
            return follower.update(robot);
        }

        @Override
        public void stop(RobotSuperstructure robot) {
            robot.drive.stop();
        }

        @Override
        public String getName() {
            return label + " [" + (follower.getCurrentSegmentIndex() + 1) + "/" + Math.max(1, follower.getTotalSegments()) + "]";
        }
    }

    public static class DriveToPoseAction extends FollowCurveAction {
        public DriveToPoseAction(double xM, double yM, double headingDeg, double maxSpeed,
                                 double posTolM, double headingTolDeg, double timeoutSec) {
            super(String.format(Locale.US, "DriveTo(%.2f,%.2f,%.0f)", xM, yM, headingDeg),
                    Collections.singletonList(AutoWaypoint.stopAt(xM, yM, headingDeg, maxSpeed)),
                    posTolM, headingTolDeg, timeoutSec);
        }
    }

    public static class DriveAndIntakeAction extends FollowCurveAction {
        public DriveAndIntakeAction(List<AutoWaypoint> waypoints, double timeoutSec) {
            super("Drive+Intake(" + (waypoints != null ? waypoints.size() : 0) + ")",
                    waypoints, 0.055, 4.0, timeoutSec);
        }

        @Override
        public void start(RobotSuperstructure robot) {
            super.start(robot);
            robot.intake.setMode(IntakeAndFeederSubsystem.Mode.COLLECT);
        }

        @Override
        public void stop(RobotSuperstructure robot) {
            super.stop(robot);
            robot.intake.setMode(IntakeAndFeederSubsystem.Mode.IDLE);
        }
    }

    public static class ShootBurstAction implements AutoAction {
        private final double fireDurationSec;
        private final double maxTotalTimeoutSec;
        private final boolean keepArmedAfter;

        private double totalElapsed = 0.0;
        private double activeFireElapsed = 0.0;
        private boolean lockedOnce = false;

        public ShootBurstAction(double fireDurationSec, double maxTotalTimeoutSec, boolean keepArmedAfter) {
            this.fireDurationSec = Math.max(0.3, fireDurationSec);
            this.maxTotalTimeoutSec = Math.max(fireDurationSec + 0.5, maxTotalTimeoutSec);
            this.keepArmedAfter = keepArmedAfter;
        }

        @Override
        public void start(RobotSuperstructure robot) {
            totalElapsed = 0.0;
            activeFireElapsed = 0.0;
            lockedOnce = false;
            robot.turret.setMode(TurretSubsystem.Mode.BASKET_LOCK);
            robot.setAutoAimFlywheelAndHood(true);
            robot.setShooterArmed(true);
            robot.setShootRequested(false, false);
        }

        @Override
        public boolean update(RobotSuperstructure robot, double dtSec) {
            totalElapsed += dtSec;
            robot.drive.stop();

            if (!lockedOnce && robot.shooter.isReadyToShoot() && robot.turret.isLockedOnTarget()) {
                lockedOnce = true;
            }
            if (lockedOnce) {
                robot.setShootRequested(true, false);
                activeFireElapsed += dtSec;
            }

            return activeFireElapsed >= fireDurationSec || totalElapsed >= maxTotalTimeoutSec;
        }

        @Override
        public void stop(RobotSuperstructure robot) {
            robot.setShootRequested(false, false);
            robot.setShooterArmed(keepArmedAfter);
        }

        @Override
        public String getName() {
            return String.format(Locale.US, "ShootBurst(%.1fs)", fireDurationSec);
        }
    }

    public static class ShootOnTheMoveCurveAction extends FollowCurveAction {
        public ShootOnTheMoveCurveAction(List<AutoWaypoint> waypoints, double timeoutSec) {
            super("SOTM-Curve(" + (waypoints != null ? waypoints.size() : 0) + ")",
                    waypoints, 0.055, 3.5, timeoutSec);
        }

        @Override
        public void start(RobotSuperstructure robot) {
            super.start(robot);
            robot.cfg.shootOnTheMoveEnabled = true;
            robot.turret.setMode(TurretSubsystem.Mode.BASKET_LOCK);
            robot.setAutoAimFlywheelAndHood(true);
            robot.setShooterArmed(true);
            robot.setShootRequested(true, false);
        }

        @Override
        public void stop(RobotSuperstructure robot) {
            super.stop(robot);
            robot.setShootRequested(false, false);
        }
    }

    public static class LiftScoreAndStowAction implements AutoAction {
        private enum Phase { RAISE, RELEASE, STOW, DONE }

        private final double liftHeightMm;
        private final double releaseOpenSec;
        private final double timeoutSec;

        private Phase phase = Phase.RAISE;
        private double phaseTimer = 0.0;
        private double totalTimer = 0.0;

        public LiftScoreAndStowAction(double liftHeightMm, double releaseOpenSec, double timeoutSec) {
            this.liftHeightMm = liftHeightMm;
            this.releaseOpenSec = Math.max(0.2, releaseOpenSec);
            this.timeoutSec = Math.max(1.5, timeoutSec);
        }

        @Override
        public void start(RobotSuperstructure robot) {
            phase = Phase.RAISE;
            phaseTimer = 0.0;
            totalTimer = 0.0;
            robot.lift.setReleaseOpen(false);
            robot.lift.setTargetHeightMm(liftHeightMm);
        }

        @Override
        public boolean update(RobotSuperstructure robot, double dtSec) {
            phaseTimer += dtSec;
            totalTimer += dtSec;
            if (totalTimer >= timeoutSec) {
                return true;
            }

            switch (phase) {
                case RAISE:
                    if (Math.abs(robot.lift.getHeightMm() - liftHeightMm) <= 22.0 || phaseTimer >= 1.4) {
                        phase = Phase.RELEASE;
                        phaseTimer = 0.0;
                        robot.lift.setReleaseOpen(true);
                    }
                    break;
                case RELEASE:
                    if (phaseTimer >= releaseOpenSec) {
                        robot.lift.setReleaseOpen(false);
                        robot.lift.setTargetHeightMm(0.0);
                        phase = Phase.STOW;
                        phaseTimer = 0.0;
                    }
                    break;
                case STOW:
                    if (robot.lift.getHeightMm() <= 25.0 || phaseTimer >= 1.4) {
                        phase = Phase.DONE;
                        return true;
                    }
                    break;
                case DONE:
                    return true;
            }
            return false;
        }

        @Override
        public void stop(RobotSuperstructure robot) {
            robot.lift.setReleaseOpen(false);
            robot.lift.setTargetHeightMm(0.0);
        }

        @Override
        public String getName() {
            return String.format(Locale.US, "LiftScore(%.0fmm:%s)", liftHeightMm, phase.name());
        }
    }

    public static class SetGateModeAction implements AutoAction {
        private final LiftAndSortSubsystem.GateMode mode;

        public SetGateModeAction(LiftAndSortSubsystem.GateMode mode) {
            this.mode = mode;
        }

        @Override
        public void start(RobotSuperstructure robot) {
            robot.lift.setGateMode(mode);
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
            return "Gate(" + mode.name() + ")";
        }
    }
}
