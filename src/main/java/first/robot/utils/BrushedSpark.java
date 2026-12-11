package first.robot.utils;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.telemetry.enums.TelemetryVerbosity;

import java.util.Optional;

import static org.wpilib.units.Units.*;

public class BrushedSpark {
    private final Mechanism mechanism;
    private final SparkMax spark;
    private final SparkMaxSim sparkSim;
    private final Config cfg;
    private final Debouncer debouncer;

    public BrushedSpark(Mechanism mechanism, SparkMax spark, Config cfg) {
        this.mechanism = mechanism;
        this.spark = spark;
        this.cfg = cfg;
        applyConfig();
        if (Robot.isSimulation()) {
            this.sparkSim = new SparkMaxSim(spark, cfg.getDCMotor());
        } else {
            sparkSim = null;
        }
        debouncer = new Debouncer(0.1, Debouncer.DebounceType.BOTH);
    }

    public Config getConfig() {
        return cfg;
    }

    private void applyConfig() {
        SparkMaxConfig sparkCfg = new SparkMaxConfig();

        sparkCfg
                .idleMode(cfg.getZeroPower().ordinal() == 0 ? IdleMode.kBrake : IdleMode.kCoast)
                .smartCurrentLimit((int) cfg.getCurrentLimit().in(Amps))
                .inverted(cfg.getInverted());
        spark.configure(sparkCfg, ResetMode.kNoResetSafeParameters, 
                DriverStationBackend.isEnabled() 
                        ? PersistMode.kNoPersistParameters 
                        : PersistMode.kPersistParameters);
    }
    
    private void publishStaticTelemetry(String path) {
        Telemetry.log(path + "/CAN Port", spark.getCanPort());
        Telemetry.log(path + "/CAN ID", spark.getDeviceId());
        Telemetry.log(path + "/Firmware Version", Robot.isSimulation() ? "N/A" : spark.getFirmwareVersion());
        Telemetry.log(path + "/Motor Type", spark.getMotorType());
        Telemetry.log(path + "/Idle Mode", cfg.getZeroPower());
        Telemetry.log(path + "/isInverted", cfg.getInverted());
        Telemetry.log(path + "/Current Limit", cfg.getCurrentLimit());
        Telemetry.log(path + "/Gearing", cfg.getGearing().getMechanismToRotorRatio());
    }

    private boolean hasPublished = false;
    /**
     * Must be called in periodic()
     */
    public void updateTelemetry() {
        if (cfg.getTelemetryEnabled()) {
            String path = "Mechanisms/" + cfg.getTelemetryName();
            if (cfg.getTelemetryVerbosity().ordinal() >= TelemetryVerbosity.LOW.ordinal()) {
                // Low-Level Telemetry
            }
            if (cfg.getTelemetryVerbosity().ordinal() >= TelemetryVerbosity.MID.ordinal()) {
                if (!hasPublished) {
                    hasPublished = true;
                    publishStaticTelemetry(path); // Publish non-changing values once.
                }
                // Mid-Level Telemetry Publishers
                Telemetry.log(path + "/Output Current", getOutputCurrent());
                Telemetry.log(path + "/Applied Output", getAppliedOutput());
                Telemetry.log(path + "/Bus Voltage", getBusVoltage());
                Telemetry.log(path + "/Current Limit Hit", getCurrentLimitHit());
                Telemetry.log(path + "/Motor Temp", getMotorTemp());

                if (Robot.isSimulation()) {
                    Telemetry.log(path + "/Sim Angular Velocity", cfg.getDCMotorSim().getAngularVelocity());
                }
            }
            if (cfg.getTelemetryVerbosity().ordinal() >= TelemetryVerbosity.HIGH.ordinal()) {
                // High-Level Telemetry Publishers
            }
        }
    }

    public void setStopped() {
        spark.setVoltage(0);
    }

    public Command runStopped() {
        return mechanism.run(coroutine -> {
            setStopped();
            coroutine.park();
        }).named("Stopped");
    }

    public void setDutyCycle(double dutyCycle) {
        spark.setThrottle(dutyCycle);
    }

    public Command runDutyCycle(double dutyCycle) {
        return mechanism.run(coroutine -> {
            setDutyCycle(dutyCycle);
            coroutine.park();
        }).whenCanceled(this::setStopped)
                .named("Run DutyCycle");
    }

    public void setVoltage(Voltage voltage) {
        spark.setVoltage(voltage);
    }

    public Command runVoltage(Voltage voltage) {
        return mechanism.run(coroutine -> {
            setVoltage(voltage);
            coroutine.park();
        }).whenCanceled(this::setStopped)
                .named("Run Voltage");
    }

    public Current getOutputCurrent() {
        return Amps.of(spark.getOutputCurrent().get());
    }

    /**
     * Checks if the current is close enough to the current limit
     * to assume the smart limit is being applied.
     *
     * @return whether the current limit is being hit.
     */
    public boolean getCurrentLimitHit() {
        return debouncer.calculate(getOutputCurrent().gte(cfg.getCurrentLimit().times(0.95)));
    }

    public double getAppliedOutput() {
        return spark.getAppliedOutput().get();
    }

    public Voltage getBusVoltage() {
        return Volts.of(spark.getBusVoltage().get());
    }

    public Temperature getMotorTemp() {
        return Celsius.of(spark.getMotorTemperature().get());
    }

    /**
     * Must be called in simulationPeriodic()
     */
    public void simIterate() {
        // Iterate physics sim
        cfg.getDCMotorSim().setInput(sparkSim.getAppliedOutput() * RoboRioSim.getVInVoltage());
        cfg.getDCMotorSim().update(0.02);
        // Iterate Rev SparkSim
        sparkSim.iterate(
                Units.radiansPerSecondToRotationsPerMinute(cfg.getDCMotorSim().getAngularVelocity() * cfg.getGearing().getMechanismToRotorRatio()),
                RoboRioSim.getVInVoltage(),
                0.02);

        // Simulate battery draw
        RoboRioSim.setVInVoltage(BatterySim.calculateDefaultBatteryLoadedVoltage(cfg.getDCMotorSim().getCurrentDraw()));
    }

    /**
     * Gets the wrapper's {@link SparkMax}.
     *
     * @return the {@link SparkMax}.
     */
    public SparkMax getMotorController() {
        return spark;
    }
    
    

    public final static class Config {
        private Optional<MotorMode> idleMode;
        private boolean isInverted;
        private boolean enableTelemetry;
        private Optional<Current> currentLimit = Optional.empty();
        private Optional<MechanismGearing> gearing = Optional.empty();
        private Optional<DCMotor> dcMotor = Optional.empty();
        private Optional<DCMotorSim> dcSim = Optional.empty();
        private Optional<String> telemetryName = Optional.empty();
        private Optional<TelemetryVerbosity> verbosity = Optional.empty();

        public Config() {
            this.isInverted = false;
            this.enableTelemetry = false;
        }

        public Config withZeroPower(MotorMode zeroPower) {
            this.idleMode = Optional.of(zeroPower);
            return this;
        }

        public MotorMode getZeroPower() {
            return idleMode.orElseGet(() -> { // If gearing isn't present report, otherwise return the set gearing.
                DriverStationErrors.reportWarning("MechanismGearing not specified, returning 'new MechanismGearing(0)'", false);
                idleMode = Optional.of(MotorMode.COAST);
                return idleMode.get();
            });
        }

        public Config withInverted(boolean isInverted) {
            this.isInverted = isInverted;
            return this;
        }

        public boolean getInverted() {
            return isInverted;
        }

        public Config withGearing(MechanismGearing gearing) {
            this.gearing = Optional.of(gearing);
            return this;
        }

        public MechanismGearing getGearing() {
            return gearing.orElseGet(() -> { // If gearing isn't present report, otherwise return the set gearing.
                DriverStationErrors.reportWarning("MechanismGearing not specified, returning new 'MechanismGearing(0)'", false);
                gearing = Optional.of(MechanismGearing.kOne);
                return gearing.get();
            });
        }

        public Config withCurrentLimit(Current ampLimit) {
            this.currentLimit = Optional.of(ampLimit);
            return this;
        }

        public Current getCurrentLimit() {
            return currentLimit.orElseGet(() -> { // If gearing isn't present report, otherwise return the set gearing.
                DriverStationErrors.reportWarning("CurrentLimit not specified, returning 'Amps.of(40)'", false);
                currentLimit = Optional.of(Amps.of(40));
                return currentLimit.get();
            });
        }

        public Config withDCMotor(DCMotor dcMotor, MomentOfInertia moi) {
            this.dcMotor = Optional.of(dcMotor);
            this.dcSim = Optional.of(new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(
                    dcMotor, moi.in(KilogramSquareMeters), getGearing().getMechanismToRotorRatio()),
                    dcMotor, 0.01, 0.01));
            return this;
        }

        public Config withDCSim(DCMotor dcMotor, DCMotorSim dcSim) {
            this.dcMotor = Optional.of(dcMotor);
            this.dcSim = Optional.of(dcSim);
            return this;
        }

        public DCMotor getDCMotor() {
            return dcMotor.orElseGet(() -> { // If gearing isn't present report, otherwise return the set gearing.
                DriverStationErrors.reportWarning("DCMotor not specified, setting to 'DCMotor.getVex775Pro(1)'", false);
                dcMotor = Optional.of(DCMotor.getVex775Pro(1));
                return dcMotor.get();
            });
        }

        public DCMotorSim getDCMotorSim() {
            return dcSim.orElseGet(() -> { // If gearing isn't present report, otherwise return the set gearing.
                DriverStationErrors.reportWarning(
                        "DCMotor not specified, setting to 'DCMotorSim(Models.singleJointedArmFromPhysicalConstants(getDCMotor(), 0.001, getGearing().getRotorToMechanismRatio()), getDCMotor(), 0.01, 0.01)'", false);
                dcSim = Optional.of(new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(
                        getDCMotor(), 0.001, getGearing().getMechanismToRotorRatio()),
                        getDCMotor(), 0.01, 0.01));
                return dcSim.get();
            });
        }

        public Config withEnableTelemetry(boolean isEnabled) {
            this.enableTelemetry = isEnabled;
            return this;
        }

        public boolean getTelemetryEnabled() {
            return enableTelemetry;
        }

        public Config withTelemetry(String telemetryName, TelemetryVerbosity verbosity) {
            this.enableTelemetry = true;
            this.telemetryName = Optional.of(telemetryName);
            this.verbosity = Optional.of(verbosity);
            return this;
        }

        public String getTelemetryName() {
            return telemetryName.orElseGet(() -> { // If gearing isn't present report, otherwise return the set gearing.
                DriverStationErrors.reportWarning("TelemetryName not specified, setting to 'Brushed Motor'", false);
                telemetryName = Optional.of("Brushed Motor");
                return telemetryName.get();
            });
        }

        public TelemetryVerbosity getTelemetryVerbosity() {
            return verbosity.orElseGet(() -> { // If gearing isn't present report, otherwise return the set gearing.
                DriverStationErrors.reportWarning("TelemetryVerbosity not specified, setting to 'TelemetryVerbosity.HIGH'", false);
                verbosity = Optional.of(TelemetryVerbosity.HIGH);
                return verbosity.get();
            });
        }
    }
}
