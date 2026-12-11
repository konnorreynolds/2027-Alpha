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
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.*;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mechanisms.Arm;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.math.ADRCConfig;
import yams.core.math.LQRConfig;
import yams.core.math.LQRController;
import yams.core.mechanisms.config.ArmConfig;
import yams.core.mechanisms.config.MechanismPositionConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.SparkWrapper;

import java.util.function.Supplier;

import static first.robot.GlobalConstants.GLOBAL_VERBOSITY;
import static first.robot.GlobalConstants.IDEAL_VOLTAGE;
import static first.robot.mechanisms.HoodMechanism.Constants.*;
import static first.robot.mechanisms.HoodMechanism.Constants.ControlConstants.HoodSetpoint;
import static first.robot.mechanisms.HoodMechanism.Constants.ControlConstants.POWERED_IDLE;
import static first.robot.mechanisms.HoodMechanism.Constants.PhysicalProperties.*;
import static first.robot.mechanisms.HoodMechanism.Constants.Tuning.*;
import static first.robot.mechanisms.HoodMechanism.Constants.Tuning.MotionProfiling.*;
import static org.wpilib.units.Units.*;

// Inner Classes Formatted as shown below
//
// Hood Mechanism
//   ├── Constants (Main Variables like CAN ID)
//          ├── ControlConstants (HoodSetpoints)
//          ├── PhysicalProperties (Length, Weight)
//          └── Tuning (PIDF, ADRC, Motion Profiling)
//   ├── Bindings (Premade input bindings)
//   ├── Commands (Premade Commands)
//   └── YAMS Constructor (The mechanism class using YAMS)

/**
 * Hood Mechanism made using a YAMS {@link Arm} mechanism. <p>
 * Inner static classes hold everything.
 */
@SuppressWarnings("UnusedReturnValue")
public class HoodMechanism implements Mechanism {
  /**
   * Hood Mechanism Constants <br>
   * A NEO with SparkMax.
   */
  public static final class Constants {
    /// Telemetry Name to use.
    public static final String TELEMETRY_NAME = "Hood";
    /// SystemCore CAN port to use.
    public static final CANPort CAN_PORT = CANPort.CAN_D0;
    /// The motor's CAN ID.
    public static final int CAN_ID = 14;
    /// DCMotor motor model representing the mechanism motor.
    public static final DCMotor DC_MOTOR = DCMotor.getNEO(1);
    /// Whether to apply brake when idling.
    public static final MotorMode IDLE_MODE = MotorMode.BRAKE;
    /// Whether to invert the motor's rotation.
    public static final boolean IS_INVERTED = false;
    /// The gearing between the motor and mechanism.
    public static final MechanismGearing GEARING = new MechanismGearing(GearBox.fromReductionStages(4, 4, 3, 56 / 40.0));
    /// Max current the motor can draw.
    public static final Current CURRENT_LIMIT = Amps.of(25);
    /// Time it takes to reach max speed from 0.
    public static final Time RAMP_RATE = Seconds.of(0.15);
    
    /// Various control constants like hoodSetpoints.
    public static final class ControlConstants {
      /// How close the hood should be to the hoodSetpoint before it's considered accurate enough to continue.
      public static final Angle ANGLE_TOLERANCE = Degrees.of(2);
      /// Whether to power the mechanism when idling. Used when it should idle at HoodSetpoint.IDLE instead of stopping the motor.
      public static final boolean POWERED_IDLE = true;

      /// HoodSetpoint enum for easy angle handling.
      public enum HoodSetpoint {
        /// Idle return angle
        IDLE(Degrees.of(0)),
        /// Low hood angle
        LOW(Degrees.of(3)),
        /// Medium hood angle
        MID(Degrees.of(8)),
        /// High hood angle
        HIGH(Degrees.of(15));

        /// The corresponding hoodSetpoint as the given {@link Angle}.
        private final Angle angle;
        /// The corresponding hoodSetpoint converted to a {@link Rotation2d}.
        private final Rotation2d rotation2d;

        /**
         * HoodSetpoint constructor to hold and convert hoodSetpoint angles.
         *
         * @param hoodSetpoint the hood's angle to correlate with this hoodSetpoint.
         */
        HoodSetpoint(Angle hoodSetpoint) {
          // Save the given hoodSetpoint.
          this.angle = hoodSetpoint;
          // Convert the given hoodSetpoint to a Rotation2d once and save it.
          this.rotation2d = new Rotation2d(hoodSetpoint);
        }

        /**
         * Gets this {@link HoodSetpoint}'s hood {@link Angle}.
         *
         * @return the hood {@link Angle} for this {@link HoodSetpoint}.
         */
        public Angle getAngle() {
          return angle;
        }

        /**
         * Gets this {@link HoodSetpoint}'s converted hood {@link Rotation2d}.
         *
         * @return the hood {@link Rotation2d} for this {@link HoodSetpoint}.
         */
        public Rotation2d getRotation2d() {
          return rotation2d;
        }
      }
    }

    /// Mechanical Properties of the Mechanism.
    public static final class PhysicalProperties {
      /// Weight of the hood mechanism.
      public static final Mass HOOD_MASS = Pounds.of(2);
      /// Hood Length, used in calculations and in sim.
      public static final Distance HOOD_LENGTH = Inches.of(8);
      /// The hard limit should be a metal physical stop.
      public static final Angle HARD_LIMIT_REVERSE = Degrees.of(0);
      public static final Angle HARD_LIMIT_FORWARD = Degrees.of(45);
      /// A soft limit so we don't constantly hit the hard limit without reason.
      public static final Angle SOFT_LIMIT_REVERSE = Degrees.of(0);
      public static final Angle SOFT_LIMIT_FORWARD = Degrees.of(45);
      // Sim Constants \\
      /// Starting Hood angle in sim.
      public static final Angle SIM_STARTING_ANGLE = Degrees.of(0);
      /// Max robot height for visualization.
      public static final Distance MAX_ROBOT_HEIGHT = Inches.of(22);
      /// Max robot width for visualization.
      public static final Distance MAX_ROBOT_WIDTH = Inches.of(29);
      /// Hood position for visualization.
      public static final Translation3d HOOD_POSITION = new Translation3d(
              Inches.of(-1.5).in(Meters),  // X-axis left positive relative to the robot center, Same as pose2d.
              Inches.of(-.5).in(Meters),   // Y-axis front positive relative to the robot center, Same as pose2d.
              Inches.of(19.75).in(Meters)); // Z-axis up relative to the floor.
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

      /// PID Controller, used to control how a value reaches a hoodSetpoint.
      public static final PIDController PID_CONTROLLER = new PIDController( // Exponential Motion Profiling
              60, // Proportional
              0,  // Integral
              0.01); // Derivative
      /// FeedForward, the extra voltages required to overcome specific forces.
      public static final ArmFeedforward FEED_FORWARD = new ArmFeedforward(
              0.1, // kS - The voltage required to overcome static friction of the mechanism.
              0.2, // kG - The voltage needed to overcome the force of gravity.
              0.0); // kV - The extra volts per velocity required to keep the mechanism spinning consistently.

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
        public static final double B0_GAIN = 0.5;
        /// The desired closed-loop settling time.
        public static final Time SETTLING_TIME = Seconds.of(0.2);
      }
    }
  }

  /// Hood Mechanism Bindings.
  public static final class Bindings {
    /// The Main {@link Robot} class used to access all public subclasses.
    private final Robot robot;
    /// The Hood Commands used to create bindings.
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
      this.commands = new Commands(robot.hood);
    }

    /**
     * Small shortcut method to get the hood in less text.
     * @return the YAMS {@link Arm} being used as the hood.
     */
    private Arm getHood() {
      return robot.hood.getHood();
    }

    /**
     * Binding that moves the hood to the given {@link HoodSetpoint}.
     *
     * @param hoodSetpoint the {@link HoodSetpoint} the hood will move to.
     * @param binding the {@link Trigger} to bind to.
     * @return this {@link Bindings} instance, for chaining.
     */
    public Bindings setHood(HoodSetpoint hoodSetpoint, Trigger binding) {
      binding.whileTrue(commands.setAngle(hoodSetpoint));
      return this;
    }

    /**
     * Binding that moves the hood at the given dutycycle.
     *
     * @param dutycycle the duty cycle to run at. [-1, 1]
     * @param binding the {@link Trigger} to bind to.
     * @return this {@link RackMechanism.Bindings} instance, for chaining.
     */
    public Bindings dutycycle(double dutycycle, Trigger binding) {
      binding
              .whileTrue(commands.dutyCycle(dutycycle))
              .onFalse(commands.stopHood());
      return this;
    }
  }

  /// Hood Mechanism {@link Command}s used in binding Controls.
  public static final class Commands {
    private final HoodMechanism hoodMechanism;

    /**
     * Commands constructor, each call reconstructs a new instance.
     * <p>
     * Typically used later like:
     * <pre>{@code
     *  private final Hood.Commands hoodCommands = new Hood.Commands(robot.hood);
     * }</pre>
     * <p>
     *
     * @param hoodMechanism the Main {@link HoodMechanism} class to register with.
     */
    public Commands(HoodMechanism hoodMechanism) {
      this.hoodMechanism = hoodMechanism;
    }

    /**
     * Small shortcut method to get the hood in less text.
     * @return the YAMS {@link Arm} being used as the hood.
     */
    private Arm getHood() {
      return hoodMechanism.getHood();
    }

    /**
     * {@link Command} that stops all voltage to the hood.
     *
     * @return a {@link Command} to stop the hood.
     */
    public Command stopHood() {
      return getHood().setVoltage(Volts.of(0));
    }

    /**
     * Moves the hood at the given duty cycle.
     *
     * @param dutycycle the duty cycle to run at. [-1, 1]
     * @return a {@link Command} to run the hood at a given duty cycle.
     */
    public Command dutyCycle(double dutycycle) {
      return getHood().set(dutycycle);
    }

    /**
     * {@link Command} that moves the hood to return to the IDLE_ANGLE
     * <p> or calls stopHood() depending on POWERED_IDLE constant.
     * <p>
     * Typically called when the hood does not have a goal.
     *
     * @return a {@link Command} to idle the hood.
     */
    public Command idleHood() {
      return POWERED_IDLE
              ? getHood().run(HoodSetpoint.IDLE.getAngle())
              : stopHood();
    }

    /**
     * {@link Command} that moves the hood to the given {@link Angle}.
     *
     * @param angle the angle goal the hood will move to.
     * @return a {@link Command} that moves the hood to the given {@link Angle}.
     */
    public Command setAngle(Angle angle) {
      return getHood().run(angle);
    }

    /**
     * {@link Command} that moves the hood to the given {@link HoodSetpoint}.
     *
     * @param hoodSetpoint the {@link HoodSetpoint} the hood will move to.
     * @return a {@link Command} that moves the hood to the given {@link HoodSetpoint}.
     */
    public Command setAngle(HoodSetpoint hoodSetpoint) {
      return getHood().run(hoodSetpoint.getAngle());
    }

    /**
     * {@link Command} that moves the hood to a constantly moving given angle supplier.
     *
     * @param angleToFollow the constantly changing angle goal the hood will move to.
     * @return a {@link Command} that moves to the given constantly changing angle.
     */
    public Command followAngle(Supplier<Angle> angleToFollow) {
      return getHood().run(angleToFollow);
    }
  }

  /// YAMS Arm Mechanism to use as the hood.
  private final Arm hood;

  /**
   * Hood Mechanism made using a YAMS {@link Arm} mechanism. <p>
   * Inner static classes hold everything.
   */
  public HoodMechanism() {
    // Create a vendor specific SparkMax object with our motor constants.
    SparkMax spark = new SparkMax(CAN_PORT, CAN_ID, SparkLowLevel.MotorType.kBrushless);
    // Apply the SMC config from Constants
    SmartMotorControllerConfig cfg = new SmartMotorControllerConfig(this)
            .withSoftLimits(SOFT_LIMIT_REVERSE, SOFT_LIMIT_FORWARD)
            .withMomentOfInertia(HOOD_LENGTH, HOOD_MASS)
            .withVoltageCompensation(IDEAL_VOLTAGE)
            .withGearing(GEARING)
            .withZeroPower(IDLE_MODE)
            .withTelemetry("motor", GLOBAL_VERBOSITY)
            .withStatorCurrentLimit(CURRENT_LIMIT)
            .withMotorInverted(IS_INVERTED)
            .withClosedLoopRampRate(RAMP_RATE)
            .withOpenLoopRampRate(RAMP_RATE)
            .withStartingPosition(SIM_STARTING_ANGLE);
    setControlType(cfg); // Auto update tuning control type from constants on build.
    // Create the YAMS SMC Object
    SmartMotorController smc = new SparkWrapper(spark, DC_MOTOR, cfg);
    // Make a position config from constants
    MechanismPositionConfig position = new MechanismPositionConfig()
            .withMaxRobotHeight(MAX_ROBOT_HEIGHT)
            .withMaxRobotLength(MAX_ROBOT_WIDTH)
            .withRelativePosition(HOOD_POSITION);
    // Add final config constants
    ArmConfig mCfg = new ArmConfig()
            .withLength(HOOD_LENGTH)
            .withHardLimits(HARD_LIMIT_REVERSE, HARD_LIMIT_FORWARD)
            .withTelemetry(TELEMETRY_NAME, GLOBAL_VERBOSITY)
            .withMechanismPositionConfig(position);
    // Make the final hood mechanism.
    hood = new Arm(mCfg, smc);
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
   * Gets the YAMS {@link Arm} object used for the Hood.
   *
   * @return the Hood's {@link Arm}.
   */
  public Arm getHood() {
    return hood;
  }

  /**
   * Gets the 3D Pose used to visualize the Mech3d Hood.
   *
   * @return the hood's {@link Pose3d} for visualization.
   */
  public Pose3d getMech3dPose() {
    return new Pose3d(HOOD_POSITION,
            new Rotation3d(
                    Degrees.zero(),
                    hood.getAngle(), // Only change is hood pitch.
                    Degrees.zero()));
  }

  /**
   * Called in Robot.robotPeriodic() loop.
   */
  public void periodic() {
    hood.updateTelemetry(); // Updates telemetry data constantly.
  }

  /**
   * Called in Robot.robotPeriodic() loop,
   * with an "if (sim)" check.
   */
  public void simulationPeriodic() {
    hood.simIterate(); // Must be called to simulate the robot, but ONLY during sim.
  }
}