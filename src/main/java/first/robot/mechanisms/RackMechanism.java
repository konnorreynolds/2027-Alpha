// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot.mechanisms;

import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;
import org.wpilib.util.Pair;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mechanisms.Elevator;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.math.ADRCConfig;
import yams.core.math.LQRConfig;
import yams.core.math.LQRController;
import yams.core.mechanisms.config.ElevatorConfig;
import yams.core.mechanisms.config.MechanismPositionConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.SparkWrapper;

import static first.robot.GlobalConstants.GLOBAL_VERBOSITY;
import static first.robot.GlobalConstants.IDEAL_VOLTAGE;
import static first.robot.mechanisms.RackMechanism.Constants.*;
import static first.robot.mechanisms.RackMechanism.Constants.ControlConstants.MAX_FAUX_EXTENSION;
import static first.robot.mechanisms.RackMechanism.Constants.ControlConstants.RackSetpoint;
import static first.robot.mechanisms.RackMechanism.Constants.PhysicalProperties.*;
import static first.robot.mechanisms.RackMechanism.Constants.Tuning.*;
import static first.robot.mechanisms.RackMechanism.Constants.Tuning.MotionProfiling.*;
import static org.wpilib.units.Units.*;

// Inner Classes Formatted as shown below
//
// Rack Mechanism
//   ├── Constants (Main Variables like CAN ID)
//          ├── ControlConstants (RackSetpoints)
//          ├── PhysicalProperties (Length, Weight)
//          └── Tuning (PIDF, ADRC, Motion Profiling)
//   ├── Bindings (Premade input bindings)
//   ├── Commands (Premade Commands)
//   └── YAMS Constructor (The mechanism class using YAMS)

/**
 * Rack Mechanism made using a YAMS {@link Elevator} mechanism. <p>
 * Inner static classes hold everything.
 */
@SuppressWarnings("UnusedReturnValue")
public class RackMechanism implements Mechanism {
  /**
   * Rack Mechanism Constants <br>
   * A NEO with SparkMax.
   */
  public static final class Constants {
    /// Telemetry Name to use.
    public static final String TELEMETRY_NAME = "Rack";
    /// SystemCore CAN port to use.
    public static final CANPort CAN_PORT = CANPort.CAN_D0;
    /// The motor's CAN ID.
    public static final int CAN_ID = 17;
    /// The follower motor's CAD ID. Presumed to be on the same port.
    public static final int FOLLOWER_ID = 16;
    /// DCMotor motor model representing the mechanism motor.
    public static final DCMotor DC_MOTOR = DCMotor.getNEO(2);
    /// Whether to apply brake when idling.
    public static final MotorMode IDLE_MODE = MotorMode.COAST;
    /// Whether to invert the motor's rotation.
    public static final boolean IS_INVERTED = true; // Follower is reverse inverted
    /// The gearing between the motor and mechanism.
    public static final MechanismGearing GEARING = new MechanismGearing(GearBox.fromReductionStages(3, 5));
    /// Max current the motor can draw.
    public static final Current CURRENT_LIMIT = Amps.of(20); // Per motor
    /// Time it takes to reach max speed from 0.
    public static final Time RAMP_RATE = Seconds.of(0.25);

    /// Various control constants like rackSetpoints.
    public static final class ControlConstants {
      /// Ratios weren't calculated properly, instead 1.829in commanded results in 1in real movement.
      /// SENSOR_DIST / REAL_DIST = MAX_FAUX_EXTENSION
      public static final double MAX_FAUX_EXTENSION = 1.829;
      /// How close the rack should be to the rackSetpoint before it's considered accurate enough to continue.
      Distance DISTANCE_TOLERANCE = Inches.of(0.5);
      /// Whether to power the mechanism when idling. Used when it should idle at RackSetpoint.IDLE instead of stopping the motor.
      public static final boolean POWERED_IDLE = false;

      /// RackSetpoint enum for easy rack velocity handling.
      public enum RackSetpoint {
        /// Idle rack distance when no goal is given
        RETRACTED(Meters.of(0 * MAX_FAUX_EXTENSION)),
        /// Extended rack distance
        EXTENDED(Inches.of(11 * MAX_FAUX_EXTENSION));

        /// The corresponding rackSetpoint as the given {@link AngularVelocity}.
        private final Distance distance;

        /**
         * RackSetpoint constructor to hold and convert rackSetpoint angles.
         *
         * @param rackSetpoint the rack's angle to correlate with this rackSetpoint.
         */
        RackSetpoint(Distance rackSetpoint) {
          // Save the given rackSetpoint.
          this.distance = rackSetpoint;
        }

        /**
         * Gets this {@link RackSetpoint}'s rack {@link Angle}.
         *
         * @return the rack {@link Angle} for this {@link RackSetpoint}.
         */
        public Distance getDistance() {
          return distance;
        }
      }
    }

    /// Mechanical Properties of the Mechanism.
    public static final class PhysicalProperties {
      /// Weight of the rack mechanism parts that spin.
      public static final Mass RACK_MASS = Pounds.of(10);
      /// Rack Length, used in calculations and in sim.
      public static final Distance RACK_LENGTH = Inches.of(8);
      /// Rack Diameter, used in calculations and in sim.
      public static final Distance PINION_CIRCUMFERENCE = Inches.of(6.66432);
      /// How angled from the floor the rack is, up is positive, Parallel is 0.
      public static final Angle ANGLE_FROM_FLOOR = Degrees.of(-10);
      /// The hard limit should be a metal physical stop.
      public static final Distance HARD_LIMIT_REVERSE = Inches.of(0);
      public static final Distance HARD_LIMIT_FORWARD = Inches.of(12);
      /// A soft limit so we don't constantly hit the hard limit without reason.
      public static final Distance SOFT_LIMIT_REVERSE = Inches.of(0);
      public static final Distance SOFT_LIMIT_FORWARD = Inches.of(12);
      // Sim Constants \\
      /// Starting rack extension in sim.
      public static final Distance SIM_STARTING_HEIGHT = Inches.of(0);
      /// Max robot height for visualization.
      public static final Distance MAX_ROBOT_HEIGHT = Inches.of(22);
      /// Max robot width for visualization.
      public static final Distance MAX_ROBOT_WIDTH = Inches.of(29);
      /// Rack position for visualization.
      public static final Translation3d RACK_POSITION = new Translation3d(
              Inches.of(0).in(Meters),  // X-axis left positive relative to the robot center, Same as pose2d.
              Inches.of(0).in(Meters),   // Y-axis front positive relative to the robot center, Same as pose2d.
              Inches.of(0).in(Meters)); // Z-axis up relative to the floor.
    }

    public static final class Tuning {
      /// ControlType Enum for auto switching ControlTypes.
      /// Tuning for each found in their subclasses.
      public enum ControlType {
        /// Basic PIDF Controller
        PIDF,
        /// Linear-Quadratic Regulator, uses motor models to determine gain values automatically.
        /// Basically SysID calculations based on physics estimations using mechanism properties.
        LQR,
        /// Active Disturbance Rejection Control, advanced control that is easy but uses more processing(less than 1% on SystemCore).
        ADRC, // ADRC ignores motion profiles.
        /// Closed Loop, no ControlType. DO NOT enable unless you have a reason.
        /// Motors will NOT know where they are. DutyCycle control ONLY!
        CLOSED_LOOP // Closed Loop ignores motion profiles.
      }

        /// Motion Profile Enum for auto switching motion profiles.
      /// A motion profile relies on the ControlType.
      public enum MotionType {
        /// Exponential Motion Profiling.
        EXPONENTIAL,
        /// Trapezoidal Motion Profiling.
        TRAPEZOIDAL,
        /// None, don't motion profile.
        NONE
      }

      /// Selected Tuning ControlType
      public static final ControlType controlType = ControlType.ADRC;
      /// Selected Tuning Motion Profile
      public static final MotionType motionType = MotionType.EXPONENTIAL;

      /// PID Controller, used to control how a value reaches a rackSetpoint.
      public static final PIDController PID_CONTROLLER = new PIDController( // Exponential Motion Profiling
              60, // Proportional
              0,  // Integral
              0.01); // Derivative
      /// FeedForward, the extra voltages required to overcome specific forces.
      public static final SimpleMotorFeedforward FEED_FORWARD = new SimpleMotorFeedforward(
              0.1, // kS - The voltage required to overcome static friction of the mechanism.
              0.0, // kV - The extra voltage per velocity required to keep the mechanism velocity consistent.
              0.0); // kA The extra voltage per acceleration required to keep the mechanism accelerating smoothly.

      /// Exponential/Trapezoidal Motion Profiling {@link ControlType} Constraints.
      /// REQUIRES PIDF Controller
      public static final class MotionProfiling {
        /// Max Control Voltage when using closed loop control. // Exponential Only
        public static final Voltage MAX_CONTROL_VOLTAGE = Volts.of(12);
        /// Max Angular Velocity when using closed loop control.
        public static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(10);
        /// Max Angular Acceleration when using closed loop control.
        public static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(50);
      }

      /// Active Disturbance Control {@link ControlType} Tuning.
      public static final class ADRC {
        /// Input gain in mechanism units per second squared per volt.
        public static final double B0_GAIN = 1;
        /// The desired closed-loop settling time.
        public static final Time SETTLING_TIME = Seconds.of(0.2);
      }
    }
  }

  /// Rack Mechanism Bindings.
  public static final class Bindings {
    /// The Main {@link Robot} class used to access all public subclasses.
    private final Robot robot;
    /// The Rack Commands used to create bindings.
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
      this.commands = new Commands(robot.rack);
    }

    /**
     * Small shortcut method to get the rack in less text.
     * @return the YAMS {@link Elevator} being used as the rack.
     */
    private Elevator getRack() {
      return robot.rack.getRack();
    }

    /**
     * Binding that moves the rack to the given {@link RackSetpoint}.
     *
     * @param rackSetpoint the {@link RackSetpoint} the rack will move to.
     * @param binding the {@link Trigger} to bind to.
     * @return this {@link Bindings} instance, for chaining.
     */
    public Bindings setPosition(RackSetpoint rackSetpoint, Trigger binding) {
      binding.onTrue(commands.setPosition(rackSetpoint));
      return this;
    }

    /**
     * Binding that moves the rack at the given dutycycle.
     *
     * @param dutycycle the duty cycle to run at. [-1, 1]
     * @param binding the {@link Trigger} to bind to.
     * @return this {@link Bindings} instance, for chaining.
     */
    public Bindings dutycycle(double dutycycle, Trigger binding) {
      binding
              .whileTrue(commands.dutyCycle(dutycycle))
              .onFalse(commands.stopRack());
      return this;
    }
  }

  /// Rack Mechanism {@link Command}s used in binding Controls.
  public static final class Commands {
    private final RackMechanism rackMechanism;

    /**
     * Commands constructor, each call reconstructs a new instance.
     * <p>
     * Typically used later like:
     * <pre>{@code
     *  private final Rack.Commands rackCommands = new Rack.Commands(robot.rack);
     * }</pre>
     * <p>
     *
     * @param rackMechanism the Main {@link RackMechanism} class to register with.
     */
    public Commands(RackMechanism rackMechanism) {
      this.rackMechanism = rackMechanism;
    }

    /**
     * Small shortcut method to get the rack in less text.
     * @return the YAMS {@link Elevator} being used as the rack.
     */
    private Elevator getRack() {
      return rackMechanism.getRack();
    }

    /**
     * {@link Command} that stops all voltage to the rack.
     *
     * @return a {@link Command} to stop the rack.
     */
    public Command stopRack() {
      return getRack().setVoltage(Volts.of(0));
    }

    /**
     * {@link Command} that moves the rack to return to the RETRACTED setpoint.
     * <p> or calls stopRack() depending on POWERED_IDLE constant.
     * <p>
     * Typically used when the rack does not have a goal.
     *
     * @return a {@link Command} to idle the rack.
     */
    public Command idleIntake() {
      return IntakeMechanism.Constants.ControlConstants.POWERED_IDLE
              ? getRack().run(RackSetpoint.RETRACTED.getDistance())
              : stopRack();
    }

    /**
     * Moves the rack at the given duty cycle.
     *
     * @param dutycycle the duty cycle to run at. [-1, 1]
     * @return a {@link Command} to run the rack at a given duty cycle.
     */
    public Command dutyCycle(double dutycycle) {
      return getRack().set(dutycycle);
    }

    /**
     * {@link Command} that moves the rack to the idle position. AKA Retracted.
     * Typically used when the rack does not have a goal.
     *
     * @return a {@link Command} to idle the rack.
     */
    public Command idleRack() {
      return getRack().run(RackSetpoint.RETRACTED.getDistance());
    }

    /**
     * {@link Command} that moved the rack to the given {@link RackSetpoint}.
     *
     * @param rackSetpoint the {@link RackSetpoint} the rack will move to.
     * @return a {@link Command} that moves to the given {@link RackSetpoint}.
     */
    public Command setPosition(RackSetpoint rackSetpoint) {
      return getRack().run(rackSetpoint.getDistance());
    }
  }

  /// Final YAMS Rack Mechanism to use as the rack.
  private final Elevator rack;

  /**
   * Rack Mechanism made using a YAMS {@link Elevator} mechanism. <p>
   * Inner static classes hold everything.
   */
  public RackMechanism() {
    // Create a vendor specific SparkMax object with our motor constants.
    SparkMax spark = new SparkMax(CAN_PORT, CAN_ID, SparkLowLevel.MotorType.kBrushless);
    SparkMax followerSpark = new SparkMax(CAN_PORT, FOLLOWER_ID, SparkLowLevel.MotorType.kBrushless);
    // Apply the SMC config from Constants
    SmartMotorControllerConfig cfg = new SmartMotorControllerConfig(this)
            .withMomentOfInertia(RACK_LENGTH, RACK_MASS)
            .withMechanismCircumference(PINION_CIRCUMFERENCE)
            .withVoltageCompensation(IDEAL_VOLTAGE)
            .withGearing(GEARING)
            .withZeroPower(IDLE_MODE)
            .withTelemetry("motor", GLOBAL_VERBOSITY)
            .withStatorCurrentLimit(CURRENT_LIMIT)
            .withMotorInverted(IS_INVERTED)
            .withClosedLoopRampRate(RAMP_RATE)
            .withOpenLoopRampRate(RAMP_RATE)
            .withSimStartingPosition(SIM_STARTING_HEIGHT)
            .withFollowers(Pair.of(followerSpark, IS_INVERTED)); // Whether the motor is inverted from the leader.
    setControlType(cfg); // Auto update tuning control type from constants on build.
    // Create the YAMS SMC Object
    SmartMotorController smc = new SparkWrapper(spark, DC_MOTOR, cfg);
    // Make a position config from constants
    MechanismPositionConfig position = new MechanismPositionConfig()
            .withMaxRobotHeight(MAX_ROBOT_HEIGHT)
            .withMaxRobotLength(MAX_ROBOT_WIDTH)
            .withRelativePosition(RACK_POSITION);
    // Add final config constants
    ElevatorConfig mCfg = new ElevatorConfig()
            .withAngle(ANGLE_FROM_FLOOR)
            .withHardLimits(HARD_LIMIT_REVERSE, HARD_LIMIT_FORWARD)
            .withCarriageWeight(RACK_MASS)
            .withHorizontalElevator()
            .withTelemetry(TELEMETRY_NAME, GLOBAL_VERBOSITY)
            .withMechanismPositionConfig(position);
    // Make the final rack mechanism.
    rack = new Elevator(mCfg, smc);
  }

  /**
   * Sets the {@link ControlType} based on constants at build.
   *
   * @param cfg the {@link SmartMotorControllerConfig} to modify.
   */
  private void setControlType(SmartMotorControllerConfig cfg) {
    switch (controlType) {
      // Active Disturbance Rejection Control Setup, Ignores Motion Profiles.
      case ADRC -> cfg
              .withADRCController(new ADRCConfig()
                  .withSystemOrder(ADRCConfig.SystemOrder.SECOND)
                  .withB0(ADRC.B0_GAIN)
                  .withSettlingTime(ADRC.SETTLING_TIME));
      // Linear-Quadratic Regulator, SysID from known or estimated physical characteristics.
      case LQR -> {
        setMotionType(cfg);
        cfg
                .withFeedforward(FEED_FORWARD)
                .withControlMode(ControlMode.CLOSED_LOOP)
                .withClosedLoopController(new LQRController(new LQRConfig(
                        DC_MOTOR,
                        GEARING,
                        KilogramSquareMeters.of(cfg.getMOI()))));
      }
      // Closed Loop, not recommended on brushless. Motors will not know what they are doing anymore.
      case CLOSED_LOOP -> cfg.withControlMode(ControlMode.CLOSED_LOOP);
      // Default to a basic PID Controller
      default -> cfg
              .withFeedforward(FEED_FORWARD)
              .withControlMode(ControlMode.CLOSED_LOOP)
              .withClosedLoopController(PID_CONTROLLER);
    }
  }

  /**
   * Sets the {@link MotionType} based on constants at build.
   *
   * @param cfg the {@link SmartMotorControllerConfig} to modify.
   */
  private void setMotionType(SmartMotorControllerConfig cfg) {
    switch (motionType) {
      // Exponentially speed up and slow down based on the motion profile constants.
      case EXPONENTIAL -> cfg
              .withExponentialProfile(
                      MAX_CONTROL_VOLTAGE,
                      MAX_ANGULAR_VELOCITY,
                      MAX_ANGULAR_ACCELERATION);
      // Linearly speed up and slow down based on the motion profile constants, like a trapezoid.
      case TRAPEZOIDAL -> cfg
              .withTrapezoidalProfile(
                      MAX_ANGULAR_VELOCITY,
                      MAX_ANGULAR_ACCELERATION);
      default -> {} // No default, don't enable if not set.
    }
  }

  /**
   * Gets the YAMS {@link Elevator} object used for the Rack.
   *
   * @return the Rack's {@link Elevator}.
   */
  public Elevator getRack() {
    return rack;
  }

  /**
   * Gets the 3D Pose used to visualize the Mech3d Rack.
   *
   * @return the rack's {@link Pose3d} for visualization.
   */
  public Pose3d getMech3dPose() {
    Distance extension = getRack().getHeight();
    return new Pose3d(RACK_POSITION.plus(
            new Translation3d(
                    extension, // Purely extension forward.
                    Inches.of(0),
                    Meters.of((extension.in(Meters) / (MAX_FAUX_EXTENSION + 1.25)) * Math.sin(10)))), // Calc real height from extension and angle.
            Rotation3d.ZERO);
  }

  /**
   * Called in Robot.robotPeriodic() loop.
   */
  public void periodic() {
    rack.updateTelemetry(); // Updates telemetry data constantly.
  }

  /**
   * Called in Robot.robotPeriodic() loop,
   * with an "if (sim)" check.
   */
  public void simulationPeriodic() {
    rack.simIterate(); // Must be called to simulate the robot, but ONLY during sim.
  }
}