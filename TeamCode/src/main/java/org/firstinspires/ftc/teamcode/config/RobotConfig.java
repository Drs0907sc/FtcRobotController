package org.firstinspires.ftc.teamcode.config;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Central configuration POJO containing all robot physical geometry, hardware directions,
 * modular turret ratio parameters, control gains, and interpolated shooter ballistics table.
 *
 * All values are synchronized with TuningStorage so live tuner adjustments immediately carry
 * over to TeleOp and Autonomous OpModes.
 */
public class RobotConfig {

    /**
     * Single calibrated shot datapoint mapping horizontal pivot-to-basket distance (m)
     * to flywheel velocity (ticks/sec), hood servo position [0..1], and projectile ToF (sec).
     */
    public static class ShotPoint {
        public double distanceM;
        public double flywheelTicksPerSec;
        public double hoodPos;
        public double timeOfFlightSec;

        public ShotPoint(double distanceM, double flywheelTicksPerSec, double hoodPos, double timeOfFlightSec) {
            this.distanceM = distanceM;
            this.flywheelTicksPerSec = flywheelTicksPerSec;
            this.hoodPos = hoodPos;
            this.timeOfFlightSec = timeOfFlightSec;
        }

        public ShotPoint copy() {
            return new ShotPoint(distanceM, flywheelTicksPerSec, hoodPos, timeOfFlightSec);
        }
    }

    // =========================================================================
    // 1. TURRET MODULAR RATIO (Most important parameter to tune if unknown)
    // =========================================================================
    public TurretRatioModel.RatioMode turretRatioMode = TurretRatioModel.RatioMode.PRESET_PLUS_EXTERNAL;
    public GoBildaMotorPreset turretMotorPreset = GoBildaMotorPreset.RPM_312;
    public double turretExternalRatio = 3.0;
    public double turretDirectTicksPerRev = 537.7 * 3.0;
    public double turretDirectTicksPerDegree = (537.7 * 3.0) / 360.0;

    // Turret polarity & mounting geometry (from simulator: mount X=-90mm, Y=0mm in 2D plane)
    public boolean turretMotorReversed = false;
    public int turretEncoderSign = 1; // +1 or -1: +angle must be CCW when viewed from above
    public double turretMountOffsetDeg = 0.0; // Robot-relative angle when encoder == 0
    public double turretOffsetForwardM = -0.090; // -90 mm along robot +X
    public double turretOffsetLeftM = 0.0;       // 0 mm lateral

    // Turret limits & wrapping
    public boolean turretContinuousRotation = false;
    public double turretMinAngleDeg = -195.0;
    public double turretMaxAngleDeg = 195.0;
    public double turretWrapHysteresisDeg = 10.0;
    public double turretMaxVelDegPerSec = 420.0;
    public double turretMaxAccelDegPerSecSq = 1800.0;

    // Turret PIDF + Chassis-Omega Feedforward (Volts, normalized to 12V)
    public double turretKp = 0.16;   // V / deg
    public double turretKi = 0.01;   // V / (deg * s)
    public double turretKd = 0.012;  // V / (deg / s)
    public double turretKv = 0.032;  // V / (deg / s) feedforward for LOS + chassis omega
    public double turretKs = 0.25;   // V static friction compensation
    public double turretIZoneDeg = 6.0;
    public double turretMaxVolts = 11.5;
    public double turretReadyToleranceDeg = 2.0;

    // =========================================================================
    // 2. DRIVETRAIN & PINPOINT LOCALIZATION
    // =========================================================================
    public boolean invertFL = true;
    public boolean invertBL = true;
    public boolean invertFR = false;
    public boolean invertBR = false;

    public double headingHoldKp = 1.8;
    public double headingHoldKd = 0.12;
    public double slowModeScale = 0.40;

    // Pinpoint configuration: false by default so pre-configured simulator Pinpoint isn't overwritten.
    // Enable in MechanismAndSensorTuner if running on a real robot or unconfigured Pinpoint.
    public boolean configurePinpointOnInit = false;
    public boolean pinpointUseSwingarmPod = false; // false = goBILDA_4_BAR_POD, true = SWINGARM
    public double pinpointXOffsetMm = 0.0;
    public double pinpointYOffsetMm = 0.0;
    public boolean pinpointXReversed = false;
    public boolean pinpointYReversed = false;
    public double velFilterAlpha = 0.40;
    public double startX_m = 0.0;
    public double startY_m = 0.0;
    public double startHeadingDeg = 0.0;

    // =========================================================================
    // 3. FIELD BASKET TARGETS (Use 2-Ray Triangulation or 1-Click Aim Set!)
    // =========================================================================
    public boolean isRedAlliance = true;
    public double redBasketX_m = 1.50;
    public double redBasketY_m = 1.50;
    public double blueBasketX_m = 1.50;
    public double blueBasketY_m = -1.50;
    public double basketX_m = 1.50;
    public double basketY_m = 1.50;
    public double basketZ_m = 0.90;

    // =========================================================================
    // 4. SHOOTER (FLYWHEEL + HOOD + SHOOT-ON-THE-MOVE)
    // =========================================================================
    public boolean flywheelMotorReversed = false;
    public boolean useCustomFlywheelControl = true;
    public double flywheelKs = 0.35;      // V
    public double flywheelKv = 0.0042;    // V / (ticks/s)
    public double flywheelKa = 0.0006;    // V / (ticks/s^2)
    public double flywheelKp = 0.0080;    // V / (ticks/s)
    public double flywheelBangBangErrorThreshold = 180.0; // ticks/s
    public double flywheelMaxTicksPerSec = 2780.0;
    public double flywheelReadyToleranceTicksPerSec = 45.0;
    public double flywheelIdleTicksPerSec = 700.0;

    // Hood servo bounds & physics approximation (50 mm flywheel radius, 0.315 m launch height)
    public double hoodMinPos = 0.05;
    public double hoodMaxPos = 0.95;
    public double hoodIdlePos = 0.35;
    public double hoodAtZeroAngleDeg = 62.0; // Launch elevation angle when hood == 0.0
    public double hoodAtOneAngleDeg = 28.0;  // Launch elevation angle when hood == 1.0
    public double flywheelRadiusM = 0.050;
    public double flywheelTicksPerRev = 28.0; // Bare 6000 RPM / 1:1 encoder ticks/rev (adjust if geared)
    public double shooterLaunchHeightM = 0.315;
    public double flywheelTransferEfficiency = 0.62;

    public boolean shootOnTheMoveEnabled = true;
    public double shotLatencyCompSec = 0.035;

    public final List<ShotPoint> shotTable = new ArrayList<ShotPoint>();

    // =========================================================================
    // 5. INTAKE, FEEDER, SORTING GATE (0.65 THRESHOLD) & LIFT (610mm HARD STOP)
    // =========================================================================
    public boolean intakeMotorReversed = false;
    public double intakeCollectPower = 1.0;
    public double intakeFeedPower = 1.0;
    public double intakeEjectPower = -0.85;
    public boolean beamBreakActiveLow = true;
    public double ballDistanceThresholdMm = 75.0;

    // Simulator sorting threshold is 0.65!
    public double gateSortingThreshold = 0.65;
    public boolean routeAIsShooter = true; // Route A (< 0.65) = Shooter, Route B (>= 0.65) = Lift
    public double gateRouteAPos = 0.25;
    public double gateRouteBPos = 0.85;

    public double releaseClosedPos = 0.15;
    public double releaseOpenPos = 0.85;

    // Lift: 18 mm spool radius -> 113.0973355 mm/rev; hard stop 610 mm
    public boolean liftMotorReversed = false;
    public double liftTicksPerMm = 537.7 / (2.0 * Math.PI * 18.0);
    public double liftMinMm = 0.0;
    public double liftMaxMm = 600.0;
    public double liftKp = 0.08;
    public double liftKd = 0.003;
    public double liftKg = 0.95;
    public double liftMaxVolts = 11.5;

    public boolean useAnalogLiftEncoder = false;
    public double liftAnalogMinV = 0.0;
    public double liftAnalogMaxV = 3.3;

    public RobotConfig() {
        resetShotTableToDefaults();
    }

    public TurretRatioModel buildTurretRatioModel() {
        TurretRatioModel model = new TurretRatioModel();
        model.setMotorPreset(turretMotorPreset);
        model.setExternalRatio(turretExternalRatio);
        if (turretRatioMode == TurretRatioModel.RatioMode.DIRECT_TICKS_PER_REV) {
            model.setDirectTicksPerRev(turretDirectTicksPerRev);
        } else if (turretRatioMode == TurretRatioModel.RatioMode.DIRECT_TICKS_PER_DEGREE) {
            model.setDirectTicksPerDegree(turretDirectTicksPerDegree);
        } else {
            model.setPresetAndExternalRatio(turretMotorPreset, turretExternalRatio);
        }
        return model;
    }

    public void applyTurretRatioModel(TurretRatioModel model) {
        if (model == null) {
            return;
        }
        this.turretRatioMode = model.getMode();
        this.turretMotorPreset = model.getMotorPreset();
        this.turretExternalRatio = model.getExternalRatio();
        this.turretDirectTicksPerRev = model.getEffectiveTicksPerRevolution();
        this.turretDirectTicksPerDegree = model.getEffectiveTicksPerDegree();
    }

    public double getGateShooterPos() {
        return routeAIsShooter ? gateRouteAPos : gateRouteBPos;
    }

    public double getGateLiftPos() {
        return routeAIsShooter ? gateRouteBPos : gateRouteAPos;
    }

    public void syncActiveBasketWithAlliance() {
        if (isRedAlliance) {
            basketX_m = redBasketX_m;
            basketY_m = redBasketY_m;
        } else {
            basketX_m = blueBasketX_m;
            basketY_m = blueBasketY_m;
        }
    }

    public void storeActiveBasketToAlliance() {
        if (isRedAlliance) {
            redBasketX_m = basketX_m;
            redBasketY_m = basketY_m;
        } else {
            blueBasketX_m = basketX_m;
            blueBasketY_m = basketY_m;
        }
    }

    public void resetShotTableToDefaults() {
        shotTable.clear();
        shotTable.add(new ShotPoint(0.8, 1280.0, 0.16, 0.34));
        shotTable.add(new ShotPoint(1.4, 1520.0, 0.28, 0.43));
        shotTable.add(new ShotPoint(2.0, 1780.0, 0.40, 0.52));
        shotTable.add(new ShotPoint(2.6, 2060.0, 0.52, 0.62));
        shotTable.add(new ShotPoint(3.3, 2380.0, 0.66, 0.74));
        shotTable.add(new ShotPoint(4.0, 2680.0, 0.78, 0.87));
        sortShotTable();
    }

    public void upsertShotPoint(double distanceM, double flywheelTicksPerSec, double hoodPos, double tofSec) {
        double mergeThresholdM = 0.12;
        ShotPoint closest = null;
        double closestDiff = Double.MAX_VALUE;
        for (ShotPoint p : shotTable) {
            double diff = Math.abs(p.distanceM - distanceM);
            if (diff < closestDiff) {
                closestDiff = diff;
                closest = p;
            }
        }
        if (closest != null && closestDiff <= mergeThresholdM) {
            closest.distanceM = distanceM;
            closest.flywheelTicksPerSec = flywheelTicksPerSec;
            closest.hoodPos = hoodPos;
            closest.timeOfFlightSec = tofSec;
        } else {
            shotTable.add(new ShotPoint(distanceM, flywheelTicksPerSec, hoodPos, tofSec));
        }
        sortShotTable();
    }

    public void sortShotTable() {
        Collections.sort(shotTable, new Comparator<ShotPoint>() {
            @Override
            public int compare(ShotPoint a, ShotPoint b) {
                return Double.compare(a.distanceM, b.distanceM);
            }
        });
    }
}
