package first.robot.mechanisms;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import first.robot.Robot;
import first.robot.utils.BrushedSpark;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import yams.commands3.mechanisms.Arm;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.enums.MotorMode;

import static first.robot.GlobalConstants.GLOBAL_VERBOSITY;
import static first.robot.mechanisms.IndexerMechanism.Constants.*;
import static first.robot.mechanisms.IndexerMechanism.Constants.ControlConstants.POWERED_IDLE;
import static first.robot.mechanisms.IndexerMechanism.Constants.PhysicalProperties.INDEXER_DIAMETER;
import static first.robot.mechanisms.IndexerMechanism.Constants.PhysicalProperties.INDEXER_MASS;
import static org.wpilib.units.Units.*;

// Inner Classes Formatted as shown below
// Brushed Mechanisms only get basic duty cycle control.
//
// Indexer Mechanism
//   ├── Constants (Main Variables like CAN ID)
//          ├── ControlConstants (IndexerSetpoints)
//   ├── Bindings (Premade input bindings)
//   ├── Commands (Premade Commands)
//   └── Brushed Mechanism Constructor (The mechanism class using YAMS-Like brushed controller)

/**
 * Indexer Mechanism made using a YAMS-Like {@link BrushedSpark} Wrapper. <p>
 * Inner static classes hold everything.
 */
@SuppressWarnings("UnusedReturnValue")
public class IndexerMechanism implements Mechanism {
    /**
     * Indexer Mechanism Constants <br>
     * A Brushed 775VexPro with SparkMax.
     */
    public static final class Constants {
        /// Telemetry Path to use.
        public static final String TELEMETRY_NAME = "Indexer";
        /// SystemCore CAN port to use.
        public static final CANPort CAN_PORT = CANPort.CAN_D0;
        /// The motor's CAN ID.
        public static final int CAN_ID = 12;
        /// DCMotor motor model representing the mechanism motor.
        public static final DCMotor DC_MOTOR = DCMotor.getNEO(1);
        /// Whether to apply brake when idling.
        public static final MotorMode IDLE_MODE = MotorMode.BRAKE;
        /// Whether to invert the motor's rotation.
        public static final boolean IS_INVERTED = false;
        /// The gearing between the motor and mechanism.
        public static final MechanismGearing GEARING = new MechanismGearing(GearBox.fromReductionStages(5, 3));
        /// Max current the motor can draw.
        public static final Current CURRENT_LIMIT = Amps.of(30);

        /// Various control constants like setpoints.
        public static final class ControlConstants {
            /// Whether to power the mechanism when idling. Used when it should idle at Indexer.IDLE instead of stopping the motor.
            public static final boolean POWERED_IDLE = false;

            /// IndexerSetpoint enum for easy indexer control handling.
            public enum IndexerSetpoint {
                /// Idle intake speed when no goal is given
                IDLE(0),
                /// Low intake speed
                LOW(0.4),
                /// Typical intake speed
                INTAKE(0.65),
                /// Typical eject speed.
                EJECT(-0.8);

                /// The corresponding setpoint as the given {@link Double} duty cycle.
                private final double dutycycle;

                /**
                 * Indexer constructor to hold and manage setpoint duty cycles.
                 *
                 * @param setpoint the indexer's duty cycle to correlate with this setpoint. [1, -1]
                 */
                IndexerSetpoint(double setpoint) {
                    // Save the given setpoint.
                    this.dutycycle = Math.clamp(setpoint, -1, 1); // Limit to valid min and max inputs.
                }

                /**
                 * Gets this {@link IndexerSetpoint}'s indexer duty cycle. [-1, 1]
                 *
                 * @return the indexer duty cycle for this {@link IndexerSetpoint}.
                 */
                public double getDutyCycle() {
                    return dutycycle;
                }
            }
        }
        /// Mechanical Properties of the Mechanism.
        public static final class PhysicalProperties {
            /// Weight of the indexer mechanism parts that spin, used in sim.
            public static final Mass INDEXER_MASS = Pounds.of(1);
            /// Indexer Diameter, used in calculations and in sim.
            public static final Distance INDEXER_DIAMETER = Inches.of(4);
        }
    }

    /// Indexer Mechanism Bindings.
    public static final class Bindings {
        /// The Main {@link Robot} class used to access all public subclasses.
        private final Robot robot;
        /// The Indexer Commands used to create bindings.
        public final Commands commands;

        /**
         * Bindings constructor, each call reconstructs a new instance.
         * This allows for instance based chaining.
         * <p>
         * Bindings have predetermined whileTrue logic, this helps prevent accidental run away commands. <p>
         * To further customize use {@code bindings.commands} to freely create a binding with premade commands.
         *
         * @param robot the Main {@link Robot} class. Used to access all subclasses.
         */
        public Bindings(Robot robot) {
            this.robot = robot;
            this.commands = new Commands(robot.indexer);
        }

        /**
         * Small shortcut method to get the indexer in less text.
         * @return the YAMS-Like {@link BrushedSpark} being used as the indexer.
         */
        private BrushedSpark getIndexer() {
            return robot.indexer.getIndexer();
        }

        /**
         * Binding that spins the indexer to the given {@link Constants.ControlConstants.IndexerSetpoint}.
         *
         * @param indexerSetpoint the {@link Constants.ControlConstants.IndexerSetpoint} the indexer will spin at.
         * @param binding the {@link Trigger} to bind to.
         * @return this {@link Bindings} instance, for chaining.
         */
        public Bindings setIndexer(Constants.ControlConstants.IndexerSetpoint indexerSetpoint, Trigger binding) {
            binding.whileTrue(commands.dutyCycle(indexerSetpoint));
            return this;
        }

        /**
         * Binding that moves the indexer at the given dutycycle.
         *
         * @param dutycycle the duty cycle to run at. [-1, 1]
         * @param binding the {@link Trigger} to bind to.
         * @return this {@link RackMechanism.Bindings} instance, for chaining.
         */
        public Bindings dutycycle(double dutycycle, Trigger binding) {
            binding.whileTrue(commands.dutyCycle(dutycycle));
            return this;
        }
    }

    /// Indexer Mechanism {@link Command}s used in binding Controls.
    public static final class Commands {
        private final IndexerMechanism indexerMechanism;

        /**
         * Commands constructor, each call reconstructs a new instance.
         * <p>
         * Typically used later like:
         * <pre>{@code
         *  private final Indexer.Commands indexerCommands = new Indexer.Commands(robot.indexer);
         * }</pre>
         * <p>
         *
         * @param indexerMechanism the Main {@link IndexerMechanism} class to register with.
         */
        public Commands(IndexerMechanism indexerMechanism) {
            this.indexerMechanism = indexerMechanism;
        }

        /**
         * Small shortcut method to get the indexer in less text.
         * @return the YAMS {@link Arm} being used as the indexer.
         */
        private BrushedSpark getIndexer() {
            return indexerMechanism.getIndexer();
        }

        /**
         * {@link Command} that stops all voltage to the indexer.
         *
         * @return a {@link Command} to stop the indexer.
         */
        public Command stopIndexer() {
            return getIndexer().runStopped();
        }

        /**
         * {@link Command} that moves the indexer to return to the IDLE setpoint.
         * <p> or calls stopIndexer() depending on POWERED_IDLE constant.
         * <p>
         *
         * Typically used when the indexer does not have a goal.
         *
         * @return a {@link Command} to idle the indexer.
         */
        public Command idleIndexer() {
            return POWERED_IDLE
                    ? getIndexer().runDutyCycle(Constants.ControlConstants.IndexerSetpoint.IDLE.getDutyCycle())
                    : stopIndexer();
        }

        /**
         * Moves the indexer at the given duty cycle.
         *
         * @param dutycycle the duty cycle to run at. [-1, 1]
         * @return a {@link Command} to run the indexer at a given duty cycle.
         */
        public Command dutyCycle(double dutycycle) {
            return getIndexer().runDutyCycle(dutycycle);
        }

        /**
         * {@link Command} that spins the indexer to the given {@link Constants.ControlConstants.IndexerSetpoint} duty cycle.
         *
         * @param indexerSetpoint the {@link Constants.ControlConstants.IndexerSetpoint} duty cycle the indexer will spin at.
         * @return a {@link Command} that spins the indexer to the given {@link Constants.ControlConstants.IndexerSetpoint} duty cycle.
         */
        public Command dutyCycle(Constants.ControlConstants.IndexerSetpoint indexerSetpoint) {
            return getIndexer().runDutyCycle(indexerSetpoint.getDutyCycle());
        }
    }



    /// Custom BrushedSpark wrapper styled like YAMS to ease simulation and telemetry integration.
    private final BrushedSpark smc;

    /**
     * Brushed Spark Max Indexer Mechanism <br>
     * Feeds fuel into the kicker.
     */
    public IndexerMechanism() {
        // Create a vendor specific SparkMax object with our brushed motor constants.
        SparkMax spark = new SparkMax(CAN_PORT, CAN_ID, MotorType.kBrushed);
        // Create the custom brushed wrapper config styled like YAMS.
        BrushedSpark.Config cfg = new BrushedSpark.Config()
                .withGearing(GEARING)
                .withZeroPower(IDLE_MODE)
                .withInverted(IS_INVERTED)
                .withCurrentLimit(CURRENT_LIMIT)
                .withDCMotor(DC_MOTOR, KilogramSquareMeters.of(0.5 * INDEXER_MASS.in(Kilograms) * Math.pow(INDEXER_DIAMETER.in(Meters) / 2, 2))) // Flywheel MOI Calculation.
                .withTelemetry(TELEMETRY_NAME, GLOBAL_VERBOSITY);
        // Create the final Brushed "SMC" with the config.
        smc = new BrushedSpark(this, spark, cfg);
    }

    /**
     * Gets the BrushedSpark object.
     *
     * @return the Indexer's {@link BrushedSpark}.
     */
    public BrushedSpark getIndexer() {
        return smc;
    }

    /**
     * Run the Indexer at the given speed. <br>
     *
     * @param indexSpeed speed to index at, positive values index in. [-1 to 1]
     * @return a {@link Command} to index.
     */
    public Command runIndexer(double indexSpeed) {
        return smc.runDutyCycle(indexSpeed);
    }

    /**
     * Stops the Indexer
     *
     * @return a {@link Command} to stop the Indexer.
     */
    public Command stopIndexer() {
        return smc.runStopped();
    }

    /**
     * Called in Robot.robotPeriodic() loop.
     */
    public void periodic() {
        smc.updateTelemetry(); // Updates telemetry data constantly.
    }

    /**
     * Called in Robot.robotPeriodic() loop,
     * with an "if (sim)" check.
     */
    public void simulationPeriodic() {
        smc.simIterate(); // Must be called to simulate the robot, but ONLY during sim.
    }
}