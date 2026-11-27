package first.robot.mechanisms;

import com.revrobotics.spark.SparkLowLevel.*;
import com.revrobotics.spark.SparkMax;
import first.robot.utils.BrushedSpark;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

import static first.robot.Constants.*;
import static first.robot.Constants.AgitatorConstants.*;

public class AgitatorMechanism implements Mechanism {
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
