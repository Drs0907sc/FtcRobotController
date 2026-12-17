package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.Locale;
import java.util.Properties;

/**
 * Simulator-safe & Android-safe tuning persistence layer.
 * Uses an in-memory static singleton so changes persist instantly across OpModes even
 * in sandboxed JVM simulators, and mirrors to a pure-Java Properties file on disk.
 * Never depends on org.json or android.graphics.
 */
public final class TuningStorage {

    private static final String TAG = "TuningStorage";
    private static final String FILE_NAME = "robot_tuning.properties";

    private static RobotConfig activeConfig;
    private static String lastStoragePath = "in-memory";

    private TuningStorage() {
    }

    public static synchronized RobotConfig getActiveConfig() {
        if (activeConfig == null) {
            activeConfig = new RobotConfig();
        }
        return activeConfig;
    }

    public static synchronized String getLastStoragePath() {
        return lastStoragePath;
    }

    public static synchronized RobotConfig load(HardwareMap hardwareMap) {
        if (activeConfig == null) {
            activeConfig = new RobotConfig();
        }
        File file = resolveStorageFile(hardwareMap);
        if (file != null && file.exists() && file.canRead()) {
            FileInputStream fis = null;
            try {
                Properties props = new Properties();
                fis = new FileInputStream(file);
                props.load(fis);
                applyProperties(props, activeConfig);
                lastStoragePath = file.getAbsolutePath();
            } catch (Throwable t) {
                RobotLog.ww(TAG, "Could not load tuning file, using active config: " + t.getMessage());
            } finally {
                if (fis != null) {
                    try {
                        fis.close();
                    } catch (Throwable ignored) {
                    }
                }
            }
        }
        return activeConfig;
    }

    public static synchronized boolean save(HardwareMap hardwareMap) {
        RobotConfig cfg = getActiveConfig();
        File file = resolveStorageFile(hardwareMap);
        if (file == null) {
            lastStoragePath = "in-memory (no writable path)";
            return false;
        }
        FileOutputStream fos = null;
        try {
            File parent = file.getParentFile();
            if (parent != null && !parent.exists()) {
                parent.mkdirs();
            }
            Properties props = toProperties(cfg);
            fos = new FileOutputStream(file);
            props.store(fos, "SimulatorFTC Robot Tuning Parameters");
            lastStoragePath = file.getAbsolutePath();
            return true;
        } catch (Throwable t) {
            RobotLog.ww(TAG, "Could not write tuning file (kept in memory): " + t.getMessage());
            lastStoragePath = "in-memory (" + t.getClass().getSimpleName() + ")";
            return false;
        } finally {
            if (fos != null) {
                try {
                    fos.close();
                } catch (Throwable ignored) {
                }
            }
        }
    }

    public static synchronized void resetToDefaults(HardwareMap hardwareMap) {
        activeConfig = new RobotConfig();
        save(hardwareMap);
    }

    private static File resolveStorageFile(HardwareMap hardwareMap) {
        try {
            if (hardwareMap != null && hardwareMap.appContext != null) {
                File dir = hardwareMap.appContext.getFilesDir();
                if (dir != null) {
                    return new File(dir, FILE_NAME);
                }
            }
        } catch (Throwable ignored) {
        }
        try {
            String userHome = System.getProperty("user.home");
            if (userHome != null && !userHome.isEmpty()) {
                return new File(userHome, ".simulator_ftc_" + FILE_NAME);
            }
        } catch (Throwable ignored) {
        }
        return null;
    }

    private static Properties toProperties(RobotConfig c) {
        Properties p = new Properties();
        p.setProperty("turretRatioMode", c.turretRatioMode.name());
        p.setProperty("turretMotorPreset", c.turretMotorPreset.name());
        p.setProperty("turretExternalRatio", Double.toString(c.turretExternalRatio));
        p.setProperty("turretDirectTicksPerRev", Double.toString(c.turretDirectTicksPerRev));
        p.setProperty("turretDirectTicksPerDegree", Double.toString(c.turretDirectTicksPerDegree));
        p.setProperty("turretMotorReversed", Boolean.toString(c.turretMotorReversed));
        p.setProperty("turretEncoderSign", Integer.toString(c.turretEncoderSign));
        p.setProperty("turretMountOffsetDeg", Double.toString(c.turretMountOffsetDeg));
        p.setProperty("turretOffsetForwardM", Double.toString(c.turretOffsetForwardM));
        p.setProperty("turretOffsetLeftM", Double.toString(c.turretOffsetLeftM));
        p.setProperty("turretContinuousRotation", Boolean.toString(c.turretContinuousRotation));
        p.setProperty("turretMinAngleDeg", Double.toString(c.turretMinAngleDeg));
        p.setProperty("turretMaxAngleDeg", Double.toString(c.turretMaxAngleDeg));
        p.setProperty("turretWrapHysteresisDeg", Double.toString(c.turretWrapHysteresisDeg));
        p.setProperty("turretMaxVelDegPerSec", Double.toString(c.turretMaxVelDegPerSec));
        p.setProperty("turretMaxAccelDegPerSecSq", Double.toString(c.turretMaxAccelDegPerSecSq));
        p.setProperty("turretKp", Double.toString(c.turretKp));
        p.setProperty("turretKi", Double.toString(c.turretKi));
        p.setProperty("turretKd", Double.toString(c.turretKd));
        p.setProperty("turretKv", Double.toString(c.turretKv));
        p.setProperty("turretKs", Double.toString(c.turretKs));
        p.setProperty("turretIZoneDeg", Double.toString(c.turretIZoneDeg));
        p.setProperty("turretMaxVolts", Double.toString(c.turretMaxVolts));
        p.setProperty("turretReadyToleranceDeg", Double.toString(c.turretReadyToleranceDeg));

        p.setProperty("invertFL", Boolean.toString(c.invertFL));
        p.setProperty("invertBL", Boolean.toString(c.invertBL));
        p.setProperty("invertFR", Boolean.toString(c.invertFR));
        p.setProperty("invertBR", Boolean.toString(c.invertBR));
        p.setProperty("headingHoldKp", Double.toString(c.headingHoldKp));
        p.setProperty("headingHoldKd", Double.toString(c.headingHoldKd));
        p.setProperty("slowModeScale", Double.toString(c.slowModeScale));
        p.setProperty("configurePinpointOnInit", Boolean.toString(c.configurePinpointOnInit));
        p.setProperty("pinpointUseSwingarmPod", Boolean.toString(c.pinpointUseSwingarmPod));
        p.setProperty("pinpointXOffsetMm", Double.toString(c.pinpointXOffsetMm));
        p.setProperty("pinpointYOffsetMm", Double.toString(c.pinpointYOffsetMm));
        p.setProperty("pinpointXReversed", Boolean.toString(c.pinpointXReversed));
        p.setProperty("pinpointYReversed", Boolean.toString(c.pinpointYReversed));
        p.setProperty("velFilterAlpha", Double.toString(c.velFilterAlpha));
        p.setProperty("startX_m", Double.toString(c.startX_m));
        p.setProperty("startY_m", Double.toString(c.startY_m));
        p.setProperty("startHeadingDeg", Double.toString(c.startHeadingDeg));

        p.setProperty("isRedAlliance", Boolean.toString(c.isRedAlliance));
        p.setProperty("redBasketX_m", Double.toString(c.redBasketX_m));
        p.setProperty("redBasketY_m", Double.toString(c.redBasketY_m));
        p.setProperty("blueBasketX_m", Double.toString(c.blueBasketX_m));
        p.setProperty("blueBasketY_m", Double.toString(c.blueBasketY_m));
        p.setProperty("basketX_m", Double.toString(c.basketX_m));
        p.setProperty("basketY_m", Double.toString(c.basketY_m));
        p.setProperty("basketZ_m", Double.toString(c.basketZ_m));

        p.setProperty("flywheelMotorReversed", Boolean.toString(c.flywheelMotorReversed));
        p.setProperty("useCustomFlywheelControl", Boolean.toString(c.useCustomFlywheelControl));
        p.setProperty("flywheelKs", Double.toString(c.flywheelKs));
        p.setProperty("flywheelKv", Double.toString(c.flywheelKv));
        p.setProperty("flywheelKa", Double.toString(c.flywheelKa));
        p.setProperty("flywheelKp", Double.toString(c.flywheelKp));
        p.setProperty("flywheelBangBangErrorThreshold", Double.toString(c.flywheelBangBangErrorThreshold));
        p.setProperty("flywheelMaxTicksPerSec", Double.toString(c.flywheelMaxTicksPerSec));
        p.setProperty("flywheelReadyToleranceTicksPerSec", Double.toString(c.flywheelReadyToleranceTicksPerSec));
        p.setProperty("flywheelIdleTicksPerSec", Double.toString(c.flywheelIdleTicksPerSec));
        p.setProperty("hoodMinPos", Double.toString(c.hoodMinPos));
        p.setProperty("hoodMaxPos", Double.toString(c.hoodMaxPos));
        p.setProperty("hoodIdlePos", Double.toString(c.hoodIdlePos));
        p.setProperty("hoodAtZeroAngleDeg", Double.toString(c.hoodAtZeroAngleDeg));
        p.setProperty("hoodAtOneAngleDeg", Double.toString(c.hoodAtOneAngleDeg));
        p.setProperty("flywheelRadiusM", Double.toString(c.flywheelRadiusM));
        p.setProperty("flywheelTicksPerRev", Double.toString(c.flywheelTicksPerRev));
        p.setProperty("shooterLaunchHeightM", Double.toString(c.shooterLaunchHeightM));
        p.setProperty("flywheelTransferEfficiency", Double.toString(c.flywheelTransferEfficiency));
        p.setProperty("shootOnTheMoveEnabled", Boolean.toString(c.shootOnTheMoveEnabled));
        p.setProperty("shotLatencyCompSec", Double.toString(c.shotLatencyCompSec));

        p.setProperty("intakeMotorReversed", Boolean.toString(c.intakeMotorReversed));
        p.setProperty("intakeCollectPower", Double.toString(c.intakeCollectPower));
        p.setProperty("intakeFeedPower", Double.toString(c.intakeFeedPower));
        p.setProperty("intakeEjectPower", Double.toString(c.intakeEjectPower));
        p.setProperty("beamBreakActiveLow", Boolean.toString(c.beamBreakActiveLow));
        p.setProperty("ballDistanceThresholdMm", Double.toString(c.ballDistanceThresholdMm));
        p.setProperty("gateSortingThreshold", Double.toString(c.gateSortingThreshold));
        p.setProperty("routeAIsShooter", Boolean.toString(c.routeAIsShooter));
        p.setProperty("gateRouteAPos", Double.toString(c.gateRouteAPos));
        p.setProperty("gateRouteBPos", Double.toString(c.gateRouteBPos));
        p.setProperty("releaseClosedPos", Double.toString(c.releaseClosedPos));
        p.setProperty("releaseOpenPos", Double.toString(c.releaseOpenPos));
        p.setProperty("liftMotorReversed", Boolean.toString(c.liftMotorReversed));
        p.setProperty("liftTicksPerMm", Double.toString(c.liftTicksPerMm));
        p.setProperty("liftMinMm", Double.toString(c.liftMinMm));
        p.setProperty("liftMaxMm", Double.toString(c.liftMaxMm));
        p.setProperty("liftKp", Double.toString(c.liftKp));
        p.setProperty("liftKd", Double.toString(c.liftKd));
        p.setProperty("liftKg", Double.toString(c.liftKg));
        p.setProperty("liftMaxVolts", Double.toString(c.liftMaxVolts));
        p.setProperty("useAnalogLiftEncoder", Boolean.toString(c.useAnalogLiftEncoder));
        p.setProperty("liftAnalogMinV", Double.toString(c.liftAnalogMinV));
        p.setProperty("liftAnalogMaxV", Double.toString(c.liftAnalogMaxV));

        p.setProperty("shotTable.count", Integer.toString(c.shotTable.size()));
        for (int i = 0; i < c.shotTable.size(); i++) {
            RobotConfig.ShotPoint sp = c.shotTable.get(i);
            p.setProperty("shotTable." + i,
                    String.format(Locale.US, "%.6f,%.4f,%.6f,%.6f",
                            sp.distanceM, sp.flywheelTicksPerSec, sp.hoodPos, sp.timeOfFlightSec));
        }
        return p;
    }

    private static void applyProperties(Properties p, RobotConfig c) {
        c.turretRatioMode = TurretRatioModel.modeFromNameSafe(p.getProperty("turretRatioMode"), c.turretRatioMode);
        c.turretMotorPreset = GoBildaMotorPreset.fromNameSafe(p.getProperty("turretMotorPreset"), c.turretMotorPreset);
        c.turretExternalRatio = getD(p, "turretExternalRatio", c.turretExternalRatio);
        c.turretDirectTicksPerRev = getD(p, "turretDirectTicksPerRev", c.turretDirectTicksPerRev);
        c.turretDirectTicksPerDegree = getD(p, "turretDirectTicksPerDegree", c.turretDirectTicksPerDegree);
        c.turretMotorReversed = getB(p, "turretMotorReversed", c.turretMotorReversed);
        c.turretEncoderSign = getI(p, "turretEncoderSign", c.turretEncoderSign);
        c.turretMountOffsetDeg = getD(p, "turretMountOffsetDeg", c.turretMountOffsetDeg);
        c.turretOffsetForwardM = getD(p, "turretOffsetForwardM", c.turretOffsetForwardM);
        c.turretOffsetLeftM = getD(p, "turretOffsetLeftM", c.turretOffsetLeftM);
        c.turretContinuousRotation = getB(p, "turretContinuousRotation", c.turretContinuousRotation);
        c.turretMinAngleDeg = getD(p, "turretMinAngleDeg", c.turretMinAngleDeg);
        c.turretMaxAngleDeg = getD(p, "turretMaxAngleDeg", c.turretMaxAngleDeg);
        c.turretWrapHysteresisDeg = getD(p, "turretWrapHysteresisDeg", c.turretWrapHysteresisDeg);
        c.turretMaxVelDegPerSec = getD(p, "turretMaxVelDegPerSec", c.turretMaxVelDegPerSec);
        c.turretMaxAccelDegPerSecSq = getD(p, "turretMaxAccelDegPerSecSq", c.turretMaxAccelDegPerSecSq);
        c.turretKp = getD(p, "turretKp", c.turretKp);
        c.turretKi = getD(p, "turretKi", c.turretKi);
        c.turretKd = getD(p, "turretKd", c.turretKd);
        c.turretKv = getD(p, "turretKv", c.turretKv);
        c.turretKs = getD(p, "turretKs", c.turretKs);
        c.turretIZoneDeg = getD(p, "turretIZoneDeg", c.turretIZoneDeg);
        c.turretMaxVolts = getD(p, "turretMaxVolts", c.turretMaxVolts);
        c.turretReadyToleranceDeg = getD(p, "turretReadyToleranceDeg", c.turretReadyToleranceDeg);

        c.invertFL = getB(p, "invertFL", c.invertFL);
        c.invertBL = getB(p, "invertBL", c.invertBL);
        c.invertFR = getB(p, "invertFR", c.invertFR);
        c.invertBR = getB(p, "invertBR", c.invertBR);
        c.headingHoldKp = getD(p, "headingHoldKp", c.headingHoldKp);
        c.headingHoldKd = getD(p, "headingHoldKd", c.headingHoldKd);
        c.slowModeScale = getD(p, "slowModeScale", c.slowModeScale);
        c.configurePinpointOnInit = getB(p, "configurePinpointOnInit", c.configurePinpointOnInit);
        c.pinpointUseSwingarmPod = getB(p, "pinpointUseSwingarmPod", c.pinpointUseSwingarmPod);
        c.pinpointXOffsetMm = getD(p, "pinpointXOffsetMm", c.pinpointXOffsetMm);
        c.pinpointYOffsetMm = getD(p, "pinpointYOffsetMm", c.pinpointYOffsetMm);
        c.pinpointXReversed = getB(p, "pinpointXReversed", c.pinpointXReversed);
        c.pinpointYReversed = getB(p, "pinpointYReversed", c.pinpointYReversed);
        c.velFilterAlpha = getD(p, "velFilterAlpha", c.velFilterAlpha);
        c.startX_m = getD(p, "startX_m", c.startX_m);
        c.startY_m = getD(p, "startY_m", c.startY_m);
        c.startHeadingDeg = getD(p, "startHeadingDeg", c.startHeadingDeg);

        c.isRedAlliance = getB(p, "isRedAlliance", c.isRedAlliance);
        c.redBasketX_m = getD(p, "redBasketX_m", c.redBasketX_m);
        c.redBasketY_m = getD(p, "redBasketY_m", c.redBasketY_m);
        c.blueBasketX_m = getD(p, "blueBasketX_m", c.blueBasketX_m);
        c.blueBasketY_m = getD(p, "blueBasketY_m", c.blueBasketY_m);
        c.basketX_m = getD(p, "basketX_m", c.basketX_m);
        c.basketY_m = getD(p, "basketY_m", c.basketY_m);
        c.basketZ_m = getD(p, "basketZ_m", c.basketZ_m);

        c.flywheelMotorReversed = getB(p, "flywheelMotorReversed", c.flywheelMotorReversed);
        c.useCustomFlywheelControl = getB(p, "useCustomFlywheelControl", c.useCustomFlywheelControl);
        c.flywheelKs = getD(p, "flywheelKs", c.flywheelKs);
        c.flywheelKv = getD(p, "flywheelKv", c.flywheelKv);
        c.flywheelKa = getD(p, "flywheelKa", c.flywheelKa);
        c.flywheelKp = getD(p, "flywheelKp", c.flywheelKp);
        c.flywheelBangBangErrorThreshold = getD(p, "flywheelBangBangErrorThreshold", c.flywheelBangBangErrorThreshold);
        c.flywheelMaxTicksPerSec = getD(p, "flywheelMaxTicksPerSec", c.flywheelMaxTicksPerSec);
        c.flywheelReadyToleranceTicksPerSec = getD(p, "flywheelReadyToleranceTicksPerSec", c.flywheelReadyToleranceTicksPerSec);
        c.flywheelIdleTicksPerSec = getD(p, "flywheelIdleTicksPerSec", c.flywheelIdleTicksPerSec);
        c.hoodMinPos = getD(p, "hoodMinPos", c.hoodMinPos);
        c.hoodMaxPos = getD(p, "hoodMaxPos", c.hoodMaxPos);
        c.hoodIdlePos = getD(p, "hoodIdlePos", c.hoodIdlePos);
        c.hoodAtZeroAngleDeg = getD(p, "hoodAtZeroAngleDeg", c.hoodAtZeroAngleDeg);
        c.hoodAtOneAngleDeg = getD(p, "hoodAtOneAngleDeg", c.hoodAtOneAngleDeg);
        c.flywheelRadiusM = getD(p, "flywheelRadiusM", c.flywheelRadiusM);
        c.flywheelTicksPerRev = getD(p, "flywheelTicksPerRev", c.flywheelTicksPerRev);
        c.shooterLaunchHeightM = getD(p, "shooterLaunchHeightM", c.shooterLaunchHeightM);
        c.flywheelTransferEfficiency = getD(p, "flywheelTransferEfficiency", c.flywheelTransferEfficiency);
        c.shootOnTheMoveEnabled = getB(p, "shootOnTheMoveEnabled", c.shootOnTheMoveEnabled);
        c.shotLatencyCompSec = getD(p, "shotLatencyCompSec", c.shotLatencyCompSec);

        c.intakeMotorReversed = getB(p, "intakeMotorReversed", c.intakeMotorReversed);
        c.intakeCollectPower = getD(p, "intakeCollectPower", c.intakeCollectPower);
        c.intakeFeedPower = getD(p, "intakeFeedPower", c.intakeFeedPower);
        c.intakeEjectPower = getD(p, "intakeEjectPower", c.intakeEjectPower);
        c.beamBreakActiveLow = getB(p, "beamBreakActiveLow", c.beamBreakActiveLow);
        c.ballDistanceThresholdMm = getD(p, "ballDistanceThresholdMm", c.ballDistanceThresholdMm);
        c.gateSortingThreshold = getD(p, "gateSortingThreshold", c.gateSortingThreshold);
        c.routeAIsShooter = getB(p, "routeAIsShooter", c.routeAIsShooter);
        c.gateRouteAPos = getD(p, "gateRouteAPos", c.gateRouteAPos);
        c.gateRouteBPos = getD(p, "gateRouteBPos", c.gateRouteBPos);
        c.releaseClosedPos = getD(p, "releaseClosedPos", c.releaseClosedPos);
        c.releaseOpenPos = getD(p, "releaseOpenPos", c.releaseOpenPos);
        c.liftMotorReversed = getB(p, "liftMotorReversed", c.liftMotorReversed);
        c.liftTicksPerMm = getD(p, "liftTicksPerMm", c.liftTicksPerMm);
        c.liftMinMm = getD(p, "liftMinMm", c.liftMinMm);
        c.liftMaxMm = getD(p, "liftMaxMm", c.liftMaxMm);
        c.liftKp = getD(p, "liftKp", c.liftKp);
        c.liftKd = getD(p, "liftKd", c.liftKd);
        c.liftKg = getD(p, "liftKg", c.liftKg);
        c.liftMaxVolts = getD(p, "liftMaxVolts", c.liftMaxVolts);
        c.useAnalogLiftEncoder = getB(p, "useAnalogLiftEncoder", c.useAnalogLiftEncoder);
        c.liftAnalogMinV = getD(p, "liftAnalogMinV", c.liftAnalogMinV);
        c.liftAnalogMaxV = getD(p, "liftAnalogMaxV", c.liftAnalogMaxV);

        int count = getI(p, "shotTable.count", -1);
        if (count > 0) {
            c.shotTable.clear();
            for (int i = 0; i < count; i++) {
                String raw = p.getProperty("shotTable." + i);
                if (raw != null) {
                    String[] parts = raw.split(",");
                    if (parts.length == 4) {
                        try {
                            c.shotTable.add(new RobotConfig.ShotPoint(
                                    Double.parseDouble(parts[0].trim()),
                                    Double.parseDouble(parts[1].trim()),
                                    Double.parseDouble(parts[2].trim()),
                                    Double.parseDouble(parts[3].trim())
                            ));
                        } catch (NumberFormatException ignored) {
                        }
                    }
                }
            }
            if (c.shotTable.isEmpty()) {
                c.resetShotTableToDefaults();
            } else {
                c.sortShotTable();
            }
        }
    }

    /**
     * Generates a ready-to-paste Java configuration snippet and writes it to RobotLog + stdout.
     */
    public static String exportJavaSnippet(RobotConfig c) {
        StringBuilder sb = new StringBuilder();
        sb.append("// === TUNED ROBOT CONFIG SNIPPET ===\n");
        sb.append(String.format(Locale.US, "turretRatioMode = TurretRatioModel.RatioMode.%s;\n", c.turretRatioMode.name()));
        sb.append(String.format(Locale.US, "turretMotorPreset = GoBildaMotorPreset.%s;\n", c.turretMotorPreset.name()));
        sb.append(String.format(Locale.US, "turretExternalRatio = %.5f;\n", c.turretExternalRatio));
        sb.append(String.format(Locale.US, "turretDirectTicksPerDegree = %.5f;\n", c.turretDirectTicksPerDegree));
        sb.append(String.format(Locale.US, "turretMotorReversed = %b; turretEncoderSign = %d;\n", c.turretMotorReversed, c.turretEncoderSign));
        sb.append(String.format(Locale.US, "turretKp = %.4f; turretKi = %.4f; turretKd = %.4f; turretKv = %.4f; turretKs = %.4f;\n",
                c.turretKp, c.turretKi, c.turretKd, c.turretKv, c.turretKs));
        sb.append(String.format(Locale.US, "basketX_m = %.4f; basketY_m = %.4f; basketZ_m = %.4f;\n",
                c.basketX_m, c.basketY_m, c.basketZ_m));
        sb.append(String.format(Locale.US, "flywheelKs = %.4f; flywheelKv = %.6f; flywheelKa = %.6f; flywheelKp = %.6f;\n",
                c.flywheelKs, c.flywheelKv, c.flywheelKa, c.flywheelKp));
        for (RobotConfig.ShotPoint sp : c.shotTable) {
            sb.append(String.format(Locale.US, "shotTable.add(new ShotPoint(%.3f, %.1f, %.4f, %.3f));\n",
                    sp.distanceM, sp.flywheelTicksPerSec, sp.hoodPos, sp.timeOfFlightSec));
        }
        String out = sb.toString();
        try {
            RobotLog.ii(TAG, out);
            System.out.println(out);
        } catch (Throwable ignored) {
        }
        return out;
    }

    private static double getD(Properties p, String key, double def) {
        String val = p.getProperty(key);
        if (val == null) {
            return def;
        }
        try {
            return Double.parseDouble(val.trim());
        } catch (NumberFormatException ignored) {
            return def;
        }
    }

    private static int getI(Properties p, String key, int def) {
        String val = p.getProperty(key);
        if (val == null) {
            return def;
        }
        try {
            return Integer.parseInt(val.trim());
        } catch (NumberFormatException ignored) {
            return def;
        }
    }

    private static boolean getB(Properties p, String key, boolean def) {
        String val = p.getProperty(key);
        if (val == null) {
            return def;
        }
        return Boolean.parseBoolean(val.trim());
    }
}
