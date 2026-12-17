package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.TuningStorage;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.math.BallisticsSolver;
import org.firstinspires.ftc.teamcode.math.MathUtil;

/**
 * Top-level robot coordinator uniting all 6 subsystems and the BallisticsSolver
 * in a deterministic, bulk-cached control loop.
 */
public class RobotSuperstructure {

    public final RobotConfig cfg;
    public final RobotHardware hw;
    public final BallisticsSolver ballistics;

    public final LocalizationSubsystem localization;
    public final MecanumDriveSubsystem drive;
    public final TurretSubsystem turret;
    public final ShooterSubsystem shooter;
    public final IntakeAndFeederSubsystem intake;
    public final LiftAndSortSubsystem lift;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private double lastLoopTimeSec = 0.0;
    private double lastDtSec = 0.02;
    private double loopHz = 50.0;

    private BallisticsSolver.AimSolution latestAimSolution = new BallisticsSolver.AimSolution();
    private IntakeAndFeederSubsystem.BallColor shooterTargetColor = IntakeAndFeederSubsystem.BallColor.YELLOW;

    private boolean shooterArmed = false;
    private boolean shootRequested = false;
    private boolean forceShootOverride = false;
    private boolean singleShotRequested = false;
    private boolean autoAimFlywheelAndHood = true;

    public RobotSuperstructure(HardwareMap hardwareMap) {
        this.cfg = TuningStorage.load(hardwareMap);
        this.hw = new RobotHardware(hardwareMap, cfg);
        this.ballistics = new BallisticsSolver();
        this.ballistics.rebuildSplines(cfg);

        this.localization = new LocalizationSubsystem(hw, cfg);
        this.drive = new MecanumDriveSubsystem(hw, cfg, localization);
        this.turret = new TurretSubsystem(hw, cfg, localization);
        this.shooter = new ShooterSubsystem(hw, cfg);
        this.intake = new IntakeAndFeederSubsystem(hw, cfg);
        this.lift = new LiftAndSortSubsystem(hw, cfg);
    }

    public void init(boolean resetPoseOnPinpoint) {
        hw.updateLoopCache(0.02);
        localization.init(resetPoseOnPinpoint);
        turret.init();
        shooter.init();
        intake.init();
        lift.init();
        loopTimer.reset();
        lastLoopTimeSec = 0.0;
    }

    public void start() {
        loopTimer.reset();
        lastLoopTimeSec = 0.0;
    }

    /**
     * Safe sensor & localization refresh for INIT loops without driving any actuators.
     */
    public void updateSensorsOnly() {
        hw.updateLoopCache(0.02);
        localization.update(0.02);
    }

    public void setShooterArmed(boolean armed) {
        this.shooterArmed = armed;
    }

    public boolean isShooterArmed() {
        return shooterArmed;
    }

    public void setShootRequested(boolean shootRequested, boolean forceOverride) {
        this.shootRequested = shootRequested;
        this.forceShootOverride = forceOverride;
    }

    public void triggerSingleShot() {
        this.singleShotRequested = true;
    }

    public void setAutoAimFlywheelAndHood(boolean enabled) {
        this.autoAimFlywheelAndHood = enabled;
    }

    public void setShooterTargetColor(IntakeAndFeederSubsystem.BallColor color) {
        this.shooterTargetColor = color;
    }

    /**
     * Runs one full deterministic robot control cycle:
     * 1) Clears Lynx bulk caches + updates Pinpoint + motor encoders once
     * 2) Updates field localization & turret pivot kinematics
     * 3) Solves Ballistics + SOTM virtual target
     * 4) Updates Turret, Shooter, Gate/Lift, and Intake/Feeder interlocks
     */
    public void update() {
        double now = loopTimer.seconds();
        double dt = MathUtil.clamp(now - lastLoopTimeSec, 0.001, 0.1);
        lastLoopTimeSec = now;
        lastDtSec = dt;
        loopHz = 0.9 * loopHz + 0.1 * (1.0 / dt);

        hw.updateLoopCache(dt);
        localization.update(dt);

        BallisticsSolver.PivotState pivot = localization.getTurretPivotState();
        latestAimSolution = ballistics.solveAimingAndShot(pivot, cfg.basketX_m, cfg.basketY_m, cfg);

        if (turret.getMode() == TurretSubsystem.Mode.BASKET_LOCK) {
            turret.setBasketLockTarget(
                    latestAimSolution.worldAimAngleDeg,
                    latestAimSolution.worldAimAngularVelDegPerSec);
        }
        turret.update(dt);

        if (singleShotRequested) {
            intake.setMode(IntakeAndFeederSubsystem.Mode.FEED_TO_SHOOT_SINGLE);
            singleShotRequested = false;
        }

        boolean singleShotActive = (intake.getMode() == IntakeAndFeederSubsystem.Mode.FEED_TO_SHOOT_SINGLE);
        boolean wantsFire = shootRequested || singleShotActive;

        if (autoAimFlywheelAndHood) {
            if (shooterArmed || wantsFire) {
                shooter.setShotParameters(latestAimSolution.flywheelTicksPerSec, latestAimSolution.hoodPos);
            } else {
                shooter.setIdle(false);
            }
        }
        shooter.update(dt);

        boolean readyToFeedShot = forceShootOverride
                || (shooter.isReadyToShoot() && turret.isLockedOnTarget());

        if (shootRequested) {
            intake.setMode(IntakeAndFeederSubsystem.Mode.FEED_TO_SHOOT_BURST);
        } else if (intake.getMode() == IntakeAndFeederSubsystem.Mode.FEED_TO_SHOOT_BURST) {
            intake.setMode(IntakeAndFeederSubsystem.Mode.IDLE);
        }

        lift.update(dt, intake.getDetectedColor(), shooterTargetColor, wantsFire);
        intake.update(dt, readyToFeedShot);
    }

    public void stopAll() {
        drive.stop();
        shooter.stopFlywheel();
        intake.setMode(IntakeAndFeederSubsystem.Mode.IDLE);
        turret.setMode(TurretSubsystem.Mode.DISABLED_COAST);
        hw.stopAllMotors();
    }

    public BallisticsSolver.AimSolution getLatestAimSolution() {
        return latestAimSolution;
    }

    public double getLastDtSec() {
        return lastDtSec;
    }

    public double getLoopHz() {
        return loopHz;
    }
}
