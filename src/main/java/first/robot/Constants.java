package first.robot;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.*;
import org.wpilib.util.Pair;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.telemetry.enums.TelemetryVerbosity;

import static org.wpilib.units.Units.*;

public final class Constants {
    // Constants Formatted the same as the files, AKA Alphabetical
    //
    // - Agitator
    // - Hood
    // - Indexer
    // - Intake
    // - Kicker
    // - Rack
    // - Shooter
    // - Swerve
    //
    // Constants are broken up like:
    // Mechanism/
    //   ├── (Main Variables like CAN ID)
    //   ├── PhysicalProperties/
    //   └── Tuning/
    //         └── Profiling/
    //
    // Some "Menus" may be missing depending on the mechanism.

    /// Global verbosity setting utilized for all mechanisms.
    public static final TelemetryVerbosity GLOBAL_VERBOSITY = TelemetryVerbosity.HIGH;
    /// Global Ideal Voltage for voltage compensation.
    public static final Voltage IDEAL_VOLTAGE = Volts.of(12);

    /**
     * Indexer Mechanism Constants <br>
     * A Brushed 775VexPro with SparkMax.
     */
    public static final class IndexerConstants {
        /// Telemetry Path to use.
        public static final String TELEMETRY_NAME = "Indexer";
        /// SystemCore CAN port to use.
        public static final CANPort CAN_PORT = CANPort.CAN_D0;
        /// The motor's CAN ID.
        public static final int CAN_ID = 12;
        /// Whether to apply brake when idling.
        public static final MotorMode IDLE_MODE = MotorMode.BRAKE;
        /// Whether to invert the motor's rotation.
        public static final boolean IS_INVERTED = false;
        /// The gearing between the motor and mechanism.
        public static final MechanismGearing GEARING = new MechanismGearing(GearBox.fromReductionStages(5, 3));
        /// Max current the motor can draw.
        public static final Current CURRENT_LIMIT = Amps.of(30);
    }

    /**
     * Kicker Mechanism Constants <br>
     * A Brushed 775VexPro with SparkMax.
     */
    public static final class KickerConstants {
        /// Telemetry Name to use.
        public static final String TELEMETRY_NAME = "Kicker";
        /// SystemCore CAN port to use.
        public static final CANPort CAN_PORT = CANPort.CAN_D0;
        /// The motor's CAN ID.
        public static final int CAN_ID = 13;
        /// Whether to apply brake when idling.
        public static final MotorMode IDLE_MODE = MotorMode.BRAKE;
        /// Whether to invert the motor's rotation.
        public static final boolean IS_INVERTED = true;
        /// The gearing between the motor and mechanism.
        public static final MechanismGearing GEARING = new MechanismGearing(GearBox.fromReductionStages(3, 3));
        /// Max current the motor can draw.
        public static final Current CURRENT_LIMIT = Amps.of(30);
    }

    /**
     * Agitator Mechanism Constants <br>
     * A Brushed 775VexPro with SparkMax.
     */
    public static final class AgitatorConstants {
        /// Telemetry Name to use, includes name.
        public static final String TELEMETRY_NAME = "Agitator";
        /// SystemCore CAN port to use.
        public static final CANPort CAN_PORT = CANPort.CAN_D0;
        /// The motor's CAN ID.
        public static final int CAN_ID = 61;
        /// Whether to apply brake when idling.
        public static final MotorMode IDLE_MODE = MotorMode.BRAKE;
        /// Whether to invert the motor's rotation.
        public static final boolean IS_INVERTED = true;
        /// The gearing between the motor and mechanism.
        public static final MechanismGearing GEARING = new MechanismGearing(GearBox.fromReductionStages(3));
        /// Max current the motor can draw.
        public static final Current CURRENT_LIMIT = Amps.of(30);
    }

    /**
     * Intake Mechanism Constants <br>
     * A NEO with SparkMax.
     */
    public static final class IntakeConstants {
        /// Telemetry Name to use.
        public static final String TELEMETRY_NAME = "Intake";
        /// SystemCore CAN port to use.
        public static final CANPort CAN_PORT = CANPort.CAN_D0;
        /// The motor's CAN ID.
        public static final int CAN_ID = 11;
        /// Whether to apply brake when idling.
        public static final MotorMode IDLE_MODE = MotorMode.BRAKE;
        /// Whether to invert the motor's rotation.
        public static final boolean IS_INVERTED = false;
        /// The gearing between the motor and mechanism.
        public static final MechanismGearing GEARING = new MechanismGearing(GearBox.fromReductionStages(3, 4));
        /// Max current the motor can draw.
        public static final Current CURRENT_LIMIT = Amps.of(35);
        /// Time it takes to reach max speed from 0.
        public static final Time RAMP_RATE = Seconds.of(0.2);
        /// Fuel capacity for physics simulation.
        public static final int FUEL_CAPACITY = 25;

        public static final class Tuning {
            /// PID Controller, used to control how a value reaches a setpoint.
            public static final PIDController PID_CONTROLLER = new PIDController( // Exponential Motion Profiling
                    20, // Proportional
                    0,  // Integral
                    0.01); // Derivative
            /// FeedForward, the extra voltages required to overcome specific forces.
            public static final SimpleMotorFeedforward FEED_FORWARD = new SimpleMotorFeedforward(
                    0.0, // kS - The voltage required to overcome static friction of the mechanism.
                    0.0, // kV - The extra volts per velocity required to keep the mechanism spinning consistently.
                    0.0); // kA - The extra volts per acceleration required to spin the mechanism up or down.

            /// Exponential Motion Profiling Constraints when using closed loop control.
            public static final class Profiling {
                /// Max Control Voltage when using closed loop control.
                public static final Voltage MAX_CONTROL_VOLTAGE = Volts.of(12);
                /// Max Angular Velocity when using closed loop control.
                public static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(180);
                /// Max Angular Acceleration when using closed loop control.
                public static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(360);
            }
        }

        /// Mechanical Properties of the Mechanism.
        public static final class PhysicalProperties {
            /// Intake Diameter, used in calculations and in sim.
            public static final Distance INTAKE_DIAMETER = Inches.of(3);
            // Sim Constants
            /// Max robot height for visualization.
            public static final Distance MAX_ROBOT_HEIGHT = Inches.of(22);
            /// Max robot width for visualization.
            public static final Distance MAX_ROBOT_WIDTH = Inches.of(29);
            /// Intake position for visualization.
            public static final Translation3d INTAKE_POSITION = new Translation3d(
                    Inches.of(-1.5).in(Meters),  // X-axis left positive relative to the robot center, Same as pose2d.
                    Inches.of(-.5).in(Meters),   // Y-axis front positive relative to the robot center, Same as pose2d.
                    Inches.of(19.75).in(Meters)); // Z-axis up relative to the floor.
        }

    }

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
