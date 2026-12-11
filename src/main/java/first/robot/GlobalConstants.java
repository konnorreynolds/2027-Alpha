package first.robot;

import org.wpilib.math.controller.PIDController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Pair;
import yams.core.telemetry.enums.TelemetryVerbosity;

import static org.wpilib.units.Units.*;

/// Global Constants used in several classes.
public final class GlobalConstants {
    /// Global verbosity setting utilized for all mechanisms.
    public static final TelemetryVerbosity GLOBAL_VERBOSITY = TelemetryVerbosity.HIGH;
    /// Global Ideal Voltage for voltage compensation.
    public static final Voltage IDEAL_VOLTAGE = Volts.of(12);

    /**
     * Swerve Drive Mechanism Constants <br>
     * MK4i NEO Setup using YAGSL Parser. <br>
     * Other constants stored in "src/main/deploy/swerve/" <br>
     * JSON files for YAGSL.
     */
    public static final class SwerveConstants {
        /// Telemetry name to use.
        public static final String TELEMETRY_NAME = "Swerve";
        /// Acceptable error allowed when auto driving to a pose.
        public static final Pair<Distance, Angle> DRIVE_TO_POSE_TOLERANCE = Pair.of(
                Inches.of(4), // Allowable Distance Error
                Degree.of(5)); // Allowable Angle Error
        /// PID Controllers used with YAMS DriveToPose. [Translation, Rotation].
        public static final Pair<PIDController, PIDController> DRIVE_TO_POSE_PID = Pair.of(
                new PIDController(4, 0, 0), // Drive to Pose Translation PID
                new PIDController(3, 0, 0)); // Drive to Pose Rotation PID.
    }
}
