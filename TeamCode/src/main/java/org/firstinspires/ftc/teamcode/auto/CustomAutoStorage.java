package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.subsystems.LiftAndSortSubsystem;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Properties;

/**
 * Persistent storage and compiler for 3 Custom Autonomous Slots.
 * Automatically coalesces consecutive CURVE_PASS_THROUGH steps with their trailing
 * DRIVE_STOP / DRIVE_AND_INTAKE / SHOOT_ON_THE_MOVE_TO step into smooth continuous curves!
 */
public final class CustomAutoStorage {

    private static final String TAG = "CustomAutoStorage";
    private static final String FILE_NAME = "custom_autos.properties";
    public static final int SLOT_COUNT = 3;

    public static class AutoSlot {
        public String name;
        public double startXM = 0.0;
        public double startYM = 0.0;
        public double startHeadingDeg = 0.0;
        public final List<CustomAutoStep> steps = new ArrayList<CustomAutoStep>();

        public AutoSlot(String name) {
            this.name = name;
        }
    }

    private static AutoSlot[] slots;
    private static String lastPath = "in-memory";

    private CustomAutoStorage() {
    }

    private static synchronized void ensureInitialized() {
        if (slots == null) {
            slots = new AutoSlot[SLOT_COUNT];
            for (int i = 0; i < SLOT_COUNT; i++) {
                slots[i] = new AutoSlot("Custom " + (i + 1));
            }
            seedDefaultSlot0(slots[0]);
        }
    }

    private static void seedDefaultSlot0(AutoSlot s) {
        s.steps.clear();
        s.startXM = 0.0;
        s.startYM = 0.0;
        s.startHeadingDeg = 0.0;
        s.steps.add(new CustomAutoStep(CustomAutoStep.StepType.DRIVE_STOP, 0.65, 0.0, 0.0, 0.72, 1.5, 585.0));
        s.steps.add(new CustomAutoStep(CustomAutoStep.StepType.SHOOT_BURST, 0.65, 0.0, 0.0, 0.70, 1.8, 585.0));
        s.steps.add(new CustomAutoStep(CustomAutoStep.StepType.CURVE_PASS_THROUGH, 1.10, -0.25, -15.0, 0.70, 1.5, 585.0));
        s.steps.add(new CustomAutoStep(CustomAutoStep.StepType.DRIVE_AND_INTAKE, 1.45, -0.35, -20.0, 0.58, 1.5, 585.0));
        s.steps.add(new CustomAutoStep(CustomAutoStep.StepType.SHOOT_ON_THE_MOVE_TO, 0.72, 0.0, 0.0, 0.68, 1.5, 585.0));
        s.steps.add(new CustomAutoStep(CustomAutoStep.StepType.SHOOT_BURST, 0.72, 0.0, 0.0, 0.70, 1.8, 585.0));
    }

    public static synchronized AutoSlot getSlot(int index) {
        ensureInitialized();
        int idx = Math.max(0, Math.min(index, SLOT_COUNT - 1));
        return slots[idx];
    }

    public static synchronized String getLastStoragePath() {
        return lastPath;
    }

    public static synchronized void load(HardwareMap hwMap) {
        ensureInitialized();
        File f = resolveFile(hwMap);
        if (f == null || !f.exists() || !f.canRead()) {
            return;
        }
        FileInputStream fis = null;
        try {
            Properties p = new Properties();
            fis = new FileInputStream(f);
            p.load(fis);
            for (int i = 0; i < SLOT_COUNT; i++) {
                String prefix = "slot" + i + ".";
                AutoSlot s = slots[i];
                s.name = p.getProperty(prefix + "name", s.name);
                s.startXM = getD(p, prefix + "startX", s.startXM);
                s.startYM = getD(p, prefix + "startY", s.startYM);
                s.startHeadingDeg = getD(p, prefix + "startH", s.startHeadingDeg);
                int count = getI(p, prefix + "count", -1);
                if (count >= 0) {
                    s.steps.clear();
                    for (int k = 0; k < count; k++) {
                        String raw = p.getProperty(prefix + "step." + k);
                        if (raw != null) {
                            String[] parts = raw.split(",");
                            if (parts.length == 7) {
                                try {
                                    CustomAutoStep.StepType type = CustomAutoStep.StepType.fromNameSafe(
                                            parts[0], CustomAutoStep.StepType.DRIVE_STOP);
                                    s.steps.add(new CustomAutoStep(
                                            type,
                                            Double.parseDouble(parts[1].trim()),
                                            Double.parseDouble(parts[2].trim()),
                                            Double.parseDouble(parts[3].trim()),
                                            Double.parseDouble(parts[4].trim()),
                                            Double.parseDouble(parts[5].trim()),
                                            Double.parseDouble(parts[6].trim())
                                    ));
                                } catch (NumberFormatException ignored) {
                                }
                            }
                        }
                    }
                }
            }
            lastPath = f.getAbsolutePath();
        } catch (Throwable t) {
            RobotLog.ww(TAG, "Load failed, using active slots: " + t.getMessage());
        } finally {
            if (fis != null) {
                try {
                    fis.close();
                } catch (Throwable ignored) {
                }
            }
        }
    }

    public static synchronized boolean save(HardwareMap hwMap) {
        ensureInitialized();
        File f = resolveFile(hwMap);
        if (f == null) {
            lastPath = "in-memory";
            return false;
        }
        FileOutputStream fos = null;
        try {
            File parent = f.getParentFile();
            if (parent != null && !parent.exists()) {
                parent.mkdirs();
            }
            Properties p = new Properties();
            for (int i = 0; i < SLOT_COUNT; i++) {
                String prefix = "slot" + i + ".";
                AutoSlot s = slots[i];
                p.setProperty(prefix + "name", s.name);
                p.setProperty(prefix + "startX", Double.toString(s.startXM));
                p.setProperty(prefix + "startY", Double.toString(s.startYM));
                p.setProperty(prefix + "startH", Double.toString(s.startHeadingDeg));
                p.setProperty(prefix + "count", Integer.toString(s.steps.size()));
                for (int k = 0; k < s.steps.size(); k++) {
                    CustomAutoStep st = s.steps.get(k);
                    p.setProperty(prefix + "step." + k, String.format(Locale.US,
                            "%s,%.4f,%.4f,%.2f,%.3f,%.3f,%.1f",
                            st.type.name(), st.xM, st.yM, st.headingDeg,
                            st.speed, st.paramSec, st.liftMm));
                }
            }
            fos = new FileOutputStream(f);
            p.store(fos, "SimulatorFTC Custom Autonomous Slots");
            lastPath = f.getAbsolutePath();
            return true;
        } catch (Throwable t) {
            RobotLog.ww(TAG, "Save failed (kept in memory): " + t.getMessage());
            lastPath = "in-memory";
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

    /**
     * Compiles a Custom Slot into an executable SequentialAction, automatically coalescing
     * consecutive CURVE_PASS_THROUGH steps with their terminating drive step into smooth curves.
     */
    public static synchronized AutoActions.SequentialAction compileSlot(
            int slotIdx, boolean mirrorY, double speedScale, double startDelaySec) {
        AutoSlot s = getSlot(slotIdx);
        AutoRoutineBuilder builder = new AutoRoutineBuilder()
                .setMirrorY(mirrorY)
                .setSpeedScale(speedScale)
                .setStartPose(s.startXM, s.startYM, s.startHeadingDeg)
                .waitSeconds(startDelaySec)
                .preArmShooter(true);

        List<AutoWaypoint> pendingCurve = new ArrayList<AutoWaypoint>();
        for (CustomAutoStep step : s.steps) {
            if (step.type == CustomAutoStep.StepType.CURVE_PASS_THROUGH) {
                pendingCurve.add(AutoWaypoint.passThrough(
                        step.xM, step.yM, step.headingDeg, step.speed, 0.28));
                continue;
            }

            if (step.type == CustomAutoStep.StepType.DRIVE_STOP) {
                pendingCurve.add(AutoWaypoint.stopAt(step.xM, step.yM, step.headingDeg, step.speed));
                double timeout = Math.max(2.5, pendingCurve.size() * 1.8);
                builder.followCurve(new ArrayList<AutoWaypoint>(pendingCurve), timeout);
                pendingCurve.clear();
                continue;
            }

            if (step.type == CustomAutoStep.StepType.DRIVE_AND_INTAKE) {
                pendingCurve.add(AutoWaypoint.stopAt(step.xM, step.yM, step.headingDeg, step.speed));
                double timeout = Math.max(3.0, pendingCurve.size() * 2.0);
                builder.driveAndIntake(new ArrayList<AutoWaypoint>(pendingCurve), timeout);
                pendingCurve.clear();
                continue;
            }

            if (step.type == CustomAutoStep.StepType.SHOOT_ON_THE_MOVE_TO) {
                pendingCurve.add(AutoWaypoint.stopAt(step.xM, step.yM, step.headingDeg, step.speed));
                double timeout = Math.max(2.8, pendingCurve.size() * 2.0);
                builder.shootOnTheMove(new ArrayList<AutoWaypoint>(pendingCurve), timeout);
                pendingCurve.clear();
                continue;
            }

            // Flush any dangling pass-through waypoints before non-driving action
            if (!pendingCurve.isEmpty()) {
                double timeout = Math.max(2.5, pendingCurve.size() * 1.8);
                builder.followCurve(new ArrayList<AutoWaypoint>(pendingCurve), timeout);
                pendingCurve.clear();
            }

            switch (step.type) {
                case SHOOT_BURST:
                    builder.shootBurst(step.paramSec, step.paramSec + 1.4, true);
                    break;
                case LIFT_SCORE_RELEASE:
                    builder.liftScoreAndStow(step.liftMm, Math.max(0.3, step.paramSec), 3.6);
                    break;
                case SET_GATE_SHOOTER:
                    builder.setGateMode(LiftAndSortSubsystem.GateMode.ROUTE_SHOOTER);
                    break;
                case SET_GATE_LIFT:
                    builder.setGateMode(LiftAndSortSubsystem.GateMode.ROUTE_LIFT);
                    break;
                case SET_GATE_AUTO_COLOR:
                    builder.setGateMode(LiftAndSortSubsystem.GateMode.AUTO_COLOR_SORT);
                    break;
                case WAIT_SECONDS:
                    builder.waitSeconds(step.paramSec);
                    break;
                default:
                    break;
            }
        }

        if (!pendingCurve.isEmpty()) {
            builder.followCurve(pendingCurve, Math.max(2.5, pendingCurve.size() * 1.8));
        }

        return builder.build();
    }

    public static synchronized String exportSlotAsJavaCode(int slotIdx) {
        AutoSlot s = getSlot(slotIdx);
        StringBuilder sb = new StringBuilder();
        sb.append("// === CUSTOM AUTO EXPORT: ").append(s.name).append(" ===\n");
        sb.append(String.format(Locale.US, "new AutoRoutineBuilder()\n    .setStartPose(%.3f, %.3f, %.1f)\n",
                s.startXM, s.startYM, s.startHeadingDeg));
        for (CustomAutoStep st : s.steps) {
            switch (st.type) {
                case DRIVE_STOP:
                    sb.append(String.format(Locale.US, "    .driveTo(%.3f, %.3f, %.1f, %.2f, 3.0)\n",
                            st.xM, st.yM, st.headingDeg, st.speed));
                    break;
                case CURVE_PASS_THROUGH:
                    sb.append(String.format(Locale.US, "    // passThrough(%.3f, %.3f, %.1f, %.2f, 0.28)\n",
                            st.xM, st.yM, st.headingDeg, st.speed));
                    break;
                case DRIVE_AND_INTAKE:
                    sb.append(String.format(Locale.US, "    .driveAndIntake(Arrays.asList(AutoWaypoint.stopAt(%.3f, %.3f, %.1f, %.2f)), 3.2)\n",
                            st.xM, st.yM, st.headingDeg, st.speed));
                    break;
                case SHOOT_ON_THE_MOVE_TO:
                    sb.append(String.format(Locale.US, "    .shootOnTheMove(Arrays.asList(AutoWaypoint.stopAt(%.3f, %.3f, %.1f, %.2f)), 3.0)\n",
                            st.xM, st.yM, st.headingDeg, st.speed));
                    break;
                case SHOOT_BURST:
                    sb.append(String.format(Locale.US, "    .shootBurst(%.2f, %.2f, true)\n",
                            st.paramSec, st.paramSec + 1.4));
                    break;
                case LIFT_SCORE_RELEASE:
                    sb.append(String.format(Locale.US, "    .liftScoreAndStow(%.1f, %.2f, 3.5)\n",
                            st.liftMm, st.paramSec));
                    break;
                case WAIT_SECONDS:
                    sb.append(String.format(Locale.US, "    .waitSeconds(%.2f)\n", st.paramSec));
                    break;
                default:
                    sb.append("    // ").append(st.type.name()).append("\n");
                    break;
            }
        }
        sb.append("    .build();\n");
        String code = sb.toString();
        try {
            RobotLog.ii(TAG, code);
            System.out.println(code);
        } catch (Throwable ignored) {
        }
        return code;
    }

    private static File resolveFile(HardwareMap hwMap) {
        try {
            if (hwMap != null && hwMap.appContext != null) {
                File dir = hwMap.appContext.getFilesDir();
                if (dir != null) {
                    return new File(dir, FILE_NAME);
                }
            }
        } catch (Throwable ignored) {
        }
        try {
            String home = System.getProperty("user.home");
            if (home != null && !home.isEmpty()) {
                return new File(home, ".simulator_ftc_" + FILE_NAME);
            }
        } catch (Throwable ignored) {
        }
        return null;
    }

    private static double getD(Properties p, String key, double def) {
        String v = p.getProperty(key);
        if (v == null) return def;
        try {
            return Double.parseDouble(v.trim());
        } catch (NumberFormatException ignored) {
            return def;
        }
    }

    private static int getI(Properties p, String key, int def) {
        String v = p.getProperty(key);
        if (v == null) return def;
        try {
            return Integer.parseInt(v.trim());
        } catch (NumberFormatException ignored) {
            return def;
        }
    }
}
