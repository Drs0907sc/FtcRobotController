package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.ArrayList;
import java.util.List;

/**
 * Simulator-safe, bulk-cached hardware abstraction layer matching the exact
 * Control Hub + Expansion Hub 2 device configuration.
 */
public class RobotHardware {

    public static class CachedMotor {
        public final String name;
        public final DcMotor motor;
        public final DcMotorEx motorEx;
        public int positionTicks = 0;
        public double velocityTicksPerSec = 0.0;

        private int lastPosTicks = 0;
        private boolean hasLastPos = false;

        public CachedMotor(String name, DcMotor motor) {
            this.name = name;
            this.motor = motor;
            this.motorEx = (motor instanceof DcMotorEx) ? (DcMotorEx) motor : null;
        }

        public boolean isAvailable() {
            return motor != null;
        }

        public void refresh(double dtSec) {
            if (motor == null) {
                return;
            }
            try {
                int pos = motor.getCurrentPosition();
                double vel;
                if (motorEx != null) {
                    vel = motorEx.getVelocity();
                    if (Double.isNaN(vel)) {
                        vel = hasLastPos ? (pos - lastPosTicks) / Math.max(1e-4, dtSec) : 0.0;
                    }
                } else {
                    vel = hasLastPos ? (pos - lastPosTicks) / Math.max(1e-4, dtSec) : 0.0;
                }
                this.positionTicks = pos;
                this.velocityTicksPerSec = vel;
                this.lastPosTicks = pos;
                this.hasLastPos = true;
            } catch (Throwable ignored) {
            }
        }

        public void setPower(double power) {
            if (motor != null) {
                motor.setPower(Range.clip(power, -1.0, 1.0));
            }
        }

        public void setVolts(double volts, double batteryVoltage) {
            double vBat = (batteryVoltage > 1.0) ? batteryVoltage : 12.0;
            setPower(volts / vBat);
        }
    }

    // Control Hub Motors
    public CachedMotor frontLeftMotor;
    public CachedMotor frontRightMotor;
    public CachedMotor backLeftMotor;
    public CachedMotor backRightMotor;

    // Expansion Hub 2 Motors
    public CachedMotor intakeMotor;
    public CachedMotor turretMotor;
    public CachedMotor flywheelMotor;
    public CachedMotor liftMotor;

    // Control Hub Servos
    public Servo hoodServo;
    public Servo releaseServo;
    public Servo gateServo;

    // Control Hub Sensors
    public DigitalChannel beamBreak;
    public DistanceSensor distanceSensor;
    public NormalizedColorSensor normalizedColorSensor;
    public ColorSensor rawColorSensor;
    public AnalogInput liftAnalogEncoder;
    public GoBildaPinpointDriver pinpoint;
    public IMU imu;

    private final List<LynxModule> allHubs = new ArrayList<LynxModule>();
    private final List<VoltageSensor> voltageSensors = new ArrayList<VoltageSensor>();
    private final List<CachedMotor> allMotors = new ArrayList<CachedMotor>();
    private final List<String> missingDevices = new ArrayList<String>();

    private double batteryVoltage = 12.0;
    private int voltageReadCounter = 0;

    public RobotHardware(HardwareMap hardwareMap, RobotConfig cfg) {
        initHubsAndVoltage(hardwareMap);

        frontLeftMotor = wrapMotor(hardwareMap, "frontLeftMotor");
        frontRightMotor = wrapMotor(hardwareMap, "frontRightMotor");
        backLeftMotor = wrapMotor(hardwareMap, "backLeftMotor");
        backRightMotor = wrapMotor(hardwareMap, "backRightMotor");

        intakeMotor = wrapMotor(hardwareMap, "intake");
        turretMotor = wrapMotor(hardwareMap, "turret");
        flywheelMotor = wrapMotor(hardwareMap, "flywheel");
        liftMotor = wrapMotor(hardwareMap, "lift");

        hoodServo = getOptional(hardwareMap, Servo.class, "hood");
        releaseServo = getOptional(hardwareMap, Servo.class, "release");
        gateServo = getOptional(hardwareMap, Servo.class, "gate");

        beamBreak = getOptional(hardwareMap, DigitalChannel.class, "beam_break");
        if (beamBreak != null) {
            try {
                beamBreak.setMode(DigitalChannel.Mode.INPUT);
            } catch (Throwable ignored) {
            }
        }

        distanceSensor = getOptional(hardwareMap, DistanceSensor.class, "distance");

        normalizedColorSensor = getOptionalSilent(hardwareMap, NormalizedColorSensor.class, "color");
        if (normalizedColorSensor == null) {
            rawColorSensor = getOptional(hardwareMap, ColorSensor.class, "color");
        } else {
            rawColorSensor = (normalizedColorSensor instanceof ColorSensor)
                    ? (ColorSensor) normalizedColorSensor : null;
        }

        liftAnalogEncoder = getOptional(hardwareMap, AnalogInput.class, "lift_encoder");
        pinpoint = getOptional(hardwareMap, GoBildaPinpointDriver.class, "pinpoint");
        imu = getOptionalSilent(hardwareMap, IMU.class, "imu");

        applyMotorConfigurations(cfg);
        readBatteryVoltageNow();
    }

    private void initHubsAndVoltage(HardwareMap hardwareMap) {
        try {
            List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
            if (hubs != null) {
                for (LynxModule hub : hubs) {
                    try {
                        hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
                        allHubs.add(hub);
                    } catch (Throwable ignored) {
                    }
                }
            }
        } catch (Throwable ignored) {
        }

        try {
            List<VoltageSensor> sensors = hardwareMap.getAll(VoltageSensor.class);
            if (sensors != null) {
                voltageSensors.addAll(sensors);
            }
        } catch (Throwable ignored) {
        }
    }

    public void applyMotorConfigurations(RobotConfig cfg) {
        configureDriveMotor(frontLeftMotor, cfg.invertFL);
        configureDriveMotor(frontRightMotor, cfg.invertFR);
        configureDriveMotor(backLeftMotor, cfg.invertBL);
        configureDriveMotor(backRightMotor, cfg.invertBR);

        configureMotor(intakeMotor, cfg.intakeMotorReversed,
                DcMotor.ZeroPowerBehavior.FLOAT, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        configureMotor(turretMotor, cfg.turretMotorReversed,
                DcMotor.ZeroPowerBehavior.BRAKE, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        configureMotor(flywheelMotor, cfg.flywheelMotorReversed,
                DcMotor.ZeroPowerBehavior.FLOAT,
                cfg.useCustomFlywheelControl ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : DcMotor.RunMode.RUN_USING_ENCODER);
        configureMotor(liftMotor, cfg.liftMotorReversed,
                DcMotor.ZeroPowerBehavior.BRAKE, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void configureDriveMotor(CachedMotor cm, boolean reversed) {
        configureMotor(cm, reversed, DcMotor.ZeroPowerBehavior.BRAKE, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void configureMotor(CachedMotor cm, boolean reversed,
                                DcMotor.ZeroPowerBehavior zpb, DcMotor.RunMode mode) {
        if (cm == null || cm.motor == null) {
            return;
        }
        try {
            cm.motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            cm.motor.setZeroPowerBehavior(zpb);
            cm.motor.setMode(mode);
        } catch (Throwable ignored) {
        }
    }

    /**
     * Must be called once at the start of every control loop before reading sensors or encoders.
     */
    public void updateLoopCache(double dtSec) {
        for (LynxModule hub : allHubs) {
            try {
                hub.clearBulkCache();
            } catch (Throwable ignored) {
            }
        }

        if (pinpoint != null) {
            try {
                pinpoint.update();
            } catch (Throwable ignored) {
            }
        }

        for (CachedMotor cm : allMotors) {
            cm.refresh(dtSec);
        }

        if ((voltageReadCounter++ % 20) == 0) {
            readBatteryVoltageNow();
        }
    }

    private void readBatteryVoltageNow() {
        double best = 0.0;
        for (VoltageSensor vs : voltageSensors) {
            try {
                double v = vs.getVoltage();
                if (!Double.isNaN(v) && v > 1.0 && v < 20.0) {
                    best = Math.max(best, v);
                }
            } catch (Throwable ignored) {
            }
        }
        batteryVoltage = (best > 1.0) ? best : 12.0;
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    public List<String> getMissingDevices() {
        return missingDevices;
    }

    public void stopAllMotors() {
        for (CachedMotor cm : allMotors) {
            cm.setPower(0.0);
        }
    }

    private CachedMotor wrapMotor(HardwareMap hw, String name) {
        DcMotor m = getOptionalSilent(hw, DcMotorEx.class, name);
        if (m == null) {
            m = getOptional(hw, DcMotor.class, name);
        }
        CachedMotor cm = new CachedMotor(name, m);
        allMotors.add(cm);
        return cm;
    }

    private <T> T getOptional(HardwareMap hw, Class<T> clazz, String name) {
        T dev = getOptionalSilent(hw, clazz, name);
        if (dev == null) {
            missingDevices.add(name);
        }
        return dev;
    }

    private <T> T getOptionalSilent(HardwareMap hw, Class<T> clazz, String name) {
        try {
            return hw.get(clazz, name);
        } catch (Throwable ignored) {
            return null;
        }
    }
}
