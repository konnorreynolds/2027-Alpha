package first.robot;

import org.wpilib.units.measure.Voltage;
import yams.core.telemetry.enums.TelemetryVerbosity;

import static org.wpilib.units.Units.Volts;

/// Global Constants used in several classes.
public final class GlobalConstants {
    /// Global verbosity setting utilized for all mechanisms.
    public static final TelemetryVerbosity GLOBAL_VERBOSITY = TelemetryVerbosity.HIGH;
    /// Global Ideal Voltage for voltage compensation.
    public static final Voltage IDEAL_VOLTAGE = Volts.of(12);
}
