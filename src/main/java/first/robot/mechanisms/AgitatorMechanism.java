package first.robot.mechanisms;

import com.revrobotics.spark.SparkLowLevel.*;
import com.revrobotics.spark.SparkMax;
import first.robot.Robot;
import first.robot.utils.BrushedSpark;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Current;
import yams.commands3.mechanisms.Arm;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.enums.MotorMode;
import static first.robot.Constants.*;
import static first.robot.mechanisms.AgitatorMechanism.Constants.*;
import static org.wpilib.units.Units.*;

// Inner Classes Formatted as shown below
// Brushed Mechanisms only get basic duty cycle control.
//
// Agitator Mechanism
//   ├── Constants (Main Variables like CAN ID)
//          ├── ControlConstants (AgitatorSetpoints)
//   ├── Bindings (Premade input bindings)
//   ├── Commands (Premade Commands)
//   └── Brushed Mechanism Constructor (The mechanism class using YAMS-Like brushed controller)

/**
 * Agitator Mechanism made using a YAMS-Like {@link BrushedSpark} Wrapper. <p>
 * Inner static classes hold everything.
 */
@SuppressWarnings("UnusedReturnValue")
public class AgitatorMechanism implements Mechanism {
    /**
     * Agitator Mechanism Constants <br>
     * A Brushed 775VexPro with SparkMax.
     */
    public static final class Constants {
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
        /// The gearing between the motor and mechanism. Used in sim.
        public static final MechanismGearing GEARING = new MechanismGearing(GearBox.fromReductionStages(3));
        /// Max current the motor can draw.
        public static final Current CURRENT_LIMIT = Amps.of(30);

        /// Various control constants like setpoints.
        public static final class ControlConstants {
            /// AgitatorSetpoint enum for easy agitator control handling.
            public enum AgitatorSetpoint {
                /// Idle agitator speed when no goal is given
                IDLE(0),
                /// Low agitator speed in
                LOW(0.25),
                /// Medium agitator speed in
                MID(0.5),
                /// High agitator speed in
                HIGH(0.8),
                /// Full agitator speed out
                EJECT(-1.0);

                /// The corresponding setpoint as the given {@link Double} duty cycle.
                private final double dutycycle;

                /**
                 * Agitator constructor to hold and manage setpoint duty cycles.
                 *
                 * @param setpoint the agitator's duty cycle to correlate with this setpoint. [1, -1]
                 */
                AgitatorSetpoint(double setpoint) {
                    // Save the given setpoint.
                    this.dutycycle = Math.clamp(setpoint, -1, 1); // Limit to valid min and max inputs.
                }

                /**
                 * Gets this {@link AgitatorSetpoint}'s agitator duty cycle. [-1, 1]
                 *
                 * @return the agitator duty cycle for this {@link AgitatorSetpoint}.
                 */
                public double getDutyCycle() {
                    return dutycycle;
                }
            }
        }
    }

    /// Agitator Mechanism Bindings.
    public static final class Bindings {
        /// The Main {@link Robot} class used to access all public subclasses.
        private final Robot robot;
        /// The Agitator Commands used to create bindings.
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
            this.commands = new Commands(robot.agitator);
        }

        /**
         * Small shortcut method to get the agitator in less text.
         * @return the YAMS-Like {@link BrushedSpark} being used as the agitator.
         */
        private BrushedSpark getAgitator() {
            return robot.agitator.getAgitator();
        }

        /**
         * Binding that spins the agitator to the given {@link ControlConstants.AgitatorSetpoint}.
         *
         * @param agitatorSetpoint the {@link ControlConstants.AgitatorSetpoint} the agitator will spin at.
         * @param binding the {@link Trigger} to bind to.
         * @return this {@link Bindings} instance, for chaining.
         */
        public Bindings setAgitator(ControlConstants.AgitatorSetpoint agitatorSetpoint, Trigger binding) {
            binding.whileTrue(commands.dutyCycle(agitatorSetpoint));
            return this;
        }

        /**
         * Binding that moves the agitator at the given dutycycle.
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

    /// Agitator Mechanism {@link Command}s used in binding Controls.
    public static final class Commands {
        private final AgitatorMechanism agitatorMechanism;

        /**
         * Commands constructor, each call reconstructs a new instance.
         * <p>
         * Typically used later like:
         * <pre>{@code
         *  private final Agitator.Commands agitatorCommands = new Agitator.Commands(robot.agitator);
         * }</pre>
         * <p>
         *
         * @param agitatorMechanism the Main {@link AgitatorMechanism} class to register with.
         */
        public Commands(AgitatorMechanism agitatorMechanism) {
            this.agitatorMechanism = agitatorMechanism;
        }

        /**
         * Small shortcut method to get the agitator in less text.
         * @return the YAMS {@link Arm} being used as the agitator.
         */
        private BrushedSpark getAgitator() {
            return agitatorMechanism.getAgitator();
        }

        /**
         * {@link Command} that stops all voltage to the agitator.
         *
         * @return a {@link Command} to stop the agitator.
         */
        public Command stopAgitator() {
            return getAgitator().runStopped();
        }

        /**
         * {@link Command} that moves the agitator to return to the IDLE setpoint.
         * Typically used when the agitator does not have a goal.
         *
         * @return a {@link Command} to idle the agitator.
         */
        public Command idleAgitator() {
            return getAgitator().runDutyCycle(ControlConstants.AgitatorSetpoint.IDLE.getDutyCycle());
        }

        /**
         * Moves the agitator at the given duty cycle.
         *
         * @param dutycycle the duty cycle to run at. [-1, 1]
         * @return a {@link Command} to run the agitator at a given duty cycle.
         */
        public Command dutyCycle(double dutycycle) {
            return getAgitator().runDutyCycle(dutycycle);
        }

        /**
         * {@link Command} that spins the agitator to the given {@link ControlConstants.AgitatorSetpoint} duty cycle.
         *
         * @param agitatorSetpoint the {@link ControlConstants.AgitatorSetpoint} duty cycle the agitator will spin at.
         * @return a {@link Command} that spins the agitator to the given {@link ControlConstants.AgitatorSetpoint} duty cycle.
         */
        public Command dutyCycle(ControlConstants.AgitatorSetpoint agitatorSetpoint) {
            return getAgitator().runDutyCycle(agitatorSetpoint.getDutyCycle());
        }
    }



    /// Custom BrushedSpark wrapper styled like YAMS to ease simulation and telemetry integration.
    private final BrushedSpark smc;

    /**
     * Brushed Spark Max Agitator Mechanism <br>
     * Feeds fuel into the kicker.
     */
    public AgitatorMechanism() {
        // Create a vendor specific SparkMax object with our brushed motor constants.
        SparkMax spark = new SparkMax(CAN_PORT, CAN_ID, MotorType.kBrushed);
        // Create the custom brushed wrapper config styled like YAMS.
        BrushedSpark.Config cfg = new BrushedSpark.Config()
                .withGearing(GEARING)
                .withZeroPower(IDLE_MODE)
                .withInverted(IS_INVERTED)
                .withCurrentLimit(CURRENT_LIMIT)
                .withTelemetry(TELEMETRY_NAME, GLOBAL_VERBOSITY);
        // Create the final Brushed "SMC" with the config.
        smc = new BrushedSpark(this, spark, cfg);
    }

    /**
     * Gets the BrushedSpark object.
     *
     * @return the Agitator's {@link BrushedSpark}.
     */
    public BrushedSpark getAgitator() {
        return smc;
    }

    /**
     * Run the Agitator at the given speed. <br>
     *
     * @param indexSpeed speed to index at, positive values index in. [-1 to 1]
     * @return a {@link Command} to index.
     */
    public Command runAgitator(double indexSpeed) {
        return smc.runDutyCycle(indexSpeed);
    }

    /**
     * Stops the Agitator
     *
     * @return a {@link Command} to stop the Agitator.
     */
    public Command stopAgitator() {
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
