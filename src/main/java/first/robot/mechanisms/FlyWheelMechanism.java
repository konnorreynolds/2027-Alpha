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
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mechanisms.FlyWheel;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.math.ADRCConfig;
import yams.core.math.LQRConfig;
import yams.core.math.LQRController;
import yams.core.mechanisms.config.FlyWheelConfig;
import yams.core.mechanisms.config.MechanismPositionConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.SparkWrapper;

import java.util.function.Supplier;

import static first.robot.GlobalConstants.GLOBAL_VERBOSITY;
import static first.robot.GlobalConstants.IDEAL_VOLTAGE;
import static first.robot.mechanisms.FlyWheelMechanism.Constants.*;
import static first.robot.mechanisms.FlyWheelMechanism.Constants.ControlConstants.*;
import static first.robot.mechanisms.FlyWheelMechanism.Constants.PhysicalProperties.*;
import static first.robot.mechanisms.FlyWheelMechanism.Constants.Tuning.*;
import static first.robot.mechanisms.FlyWheelMechanism.Constants.Tuning.MotionProfiling.*;
import static org.wpilib.units.Units.*;

// Inner Classes Formatted as shown below
//
// FlyWheel Mechanism
//   ├── Constants (Main Variables like CAN ID)
//          ├── ControlConstants (FlyWheelSetpoints)
//          ├── PhysicalProperties (Diameter, Weight)
//          └── Tuning (PIDF, ADRC, Motion Profiling)
//   ├── Bindings (Premade input bindings)
//   ├── Commands (Premade Commands)
//   └── YAMS Constructor (The mechanism class using YAMS)

/**
 * FlyWheel Mechanism made using a YAMS {@link FlyWheel} mechanism. <p>
 * Inner static classes hold everything.
 */
@SuppressWarnings("UnusedReturnValue")
public class FlyWheelMechanism implements Mechanism {
  /**
   * FlyWheel Mechanism Constants <br>
   * A NEO with SparkMax.
   */
  public static final class Constants {
    /// Telemetry Name to use.
    public static final String TELEMETRY_NAME = "FlyWheel";
    /// SystemCore CAN port to use.
    public static final CANPort CAN_PORT = CANPort.CAN_D0;
    /// The motor's CAN ID.
    public static final int CAN_ID = 15;
    /// DCMotor motor model representing the mechanism motor.
    public static final DCMotor DC_MOTOR = DCMotor.getNEO(1);
    /// Whether to apply brake when idling.
    public static final MotorMode IDLE_MODE = MotorMode.BRAKE;
    /// Whether to invert the motor's rotation.
    public static final boolean IS_INVERTED = true;
    /// The gearing between the motor and mechanism.
    public static final MechanismGearing GEARING = new MechanismGearing(GearBox.fromReductionStages(1));
    /// Max current the motor can draw.
    public static final Current CURRENT_LIMIT = Amps.of(60);
    /// Time it takes to reach max speed from 0.
    public static final Time RAMP_RATE = Seconds.of(0.0);

    /// Various control constants like setpoints.
    public static final class ControlConstants {
      /// How accurate the velocity should be to the setpoint before it's considered accurate enough to continue.
      public static final AngularVelocity VELOCITY_TOLERANCE = RotationsPerSecond.of(10);
      /// Whether to power the mechanism when idling. Used when it should idle at FlyWheelSetpoint.IDLE instead of stopping the motor.
      public static final boolean POWERED_IDLE = false;

      /// FlyWheelSetpoint enum for easy flywheel velocity handling.
      public enum FlyWheelSetpoint {
        /// Idle flywheel speed when no goal is given
        IDLE(RotationsPerSecond.of(0)),
        /// Low flywheel velocity
        LOW(RotationsPerSecond.of(40)),
        /// Medium flywheel velocity
        MID(RotationsPerSecond.of(50)),
        /// High flywheel velocity
        HIGH(RotationsPerSecond.of(80));

        /// The corresponding setpoint as the given {@link AngularVelocity}.
        private final AngularVelocity angularVelocity;

        /**
         * FlyWheelSetpoint constructor to hold and convert setpoint angles.
         *
         * @param setpoint the flywheel's angle to correlate with this setpoint.
         */
        FlyWheelSetpoint(AngularVelocity setpoint) {
          // Save the given setpoint.
          this.angularVelocity = setpoint;
        }

        /**
         * Gets this {@link FlyWheelSetpoint}'s flywheel {@link Angle}.
         *
         * @return the flywheel {@link Angle} for this {@link FlyWheelSetpoint}.
         */
        public AngularVelocity getVelocity() {
          return angularVelocity;
        }
      }
    }

    /// Mechanical Properties of the Mechanism.
    public static final class PhysicalProperties {
      /// Weight of the flywheel mechanism parts that spin.
      public static final Mass FLYWHEEL_MASS = Pounds.of(2);
      /// FlyWheel Diameter, used in calculations and in sim.
      public static final Distance FLYWHEEL_DIAMETER = Inches.of(8);
      // Sim Constants \\
      /// Max robot height for visualization.
      public static final Distance MAX_ROBOT_HEIGHT = Inches.of(22);
      /// Max robot width for visualization.
      public static final Distance MAX_ROBOT_WIDTH = Inches.of(29);
      /// FlyWheel position for visualization.
      public static final Translation3d FLYWHEEL_POSITION = new Translation3d(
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

      /// PID Controller, used to control how a value reaches a setpoint.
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

  /// FlyWheel Mechanism Bindings.
  public static final class Bindings {
    /// The Main {@link Robot} class used to access all public subclasses.
    private final Robot robot;
    /// The FlyWheel Commands used to create bindings.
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
      this.commands = new Commands(robot.flywheel);
    }

    /**
     * Small shortcut method to get the flywheel in less text.
     * @return the YAMS {@link FlyWheel} being used as the flywheel.
     */
    private FlyWheel getFlyWheel() {
      return robot.flywheel.getFlyWheel();
    }

    /**
     * {@link Command} that spins up the flywheel to the given {@link FlyWheelSetpoint}.
     *
     * @param setpoint the {@link FlyWheelSetpoint} the flywheel will spin up to.
     * @param binding the {@link Trigger} to bind to.
     * @return this {@link Bindings} instance, for chaining.
     */
    public Bindings setVelocity(FlyWheelSetpoint setpoint, Trigger binding) {
      binding
              .whileTrue(commands.setVelocity(setpoint))
              .onFalse(commands.stopFlyWheel());
      return this;
    }
  }

  /// FlyWheel Mechanism {@link Command}s used in binding Controls.
  public static final class Commands {
    private final FlyWheelMechanism flywheelMechanism;

    /**
     * Commands constructor, each call reconstructs a new instance.
     * <p>
     * Typically used later like:
     * <pre>{@code
     *  private final FlyWheel.Commands flywheelCommands = new FlyWheel.Commands(robot.flywheel);
     * }</pre>
     * <p>
     *
     * @param flywheelMechanism the Main {@link FlyWheelMechanism} class to register with.
     */
    public Commands(FlyWheelMechanism flywheelMechanism) {
      this.flywheelMechanism = flywheelMechanism;
    }

    /**
     * Small shortcut method to get the flywheel in less text.
     * @return the YAMS {@link FlyWheel} being used as the flywheel.
     */
    private FlyWheel getFlyWheel() {
      return flywheelMechanism.getFlyWheel();
    }

    /**
     * {@link Command} that stops all voltage to the flywheel.
     *
     * @return a {@link Command} to stop the flywheel.
     */
    public Command stopFlyWheel() {
      return getFlyWheel().setVoltage(Volts.of(0));
    }

    /**
     * {@link Command} that spins the flywheel to the IDLE speed, typically 0.
     * <p> or calls stopFlyWheel() depending on POWERED_IDLE constant.
     * <p>
     * 
     * Typically used when the flywheel does not have a goal.
     *
     * @return a {@link Command} to idle the flywheel.
     */
    public Command idleFlyWheel() {
      return POWERED_IDLE
              ? getFlyWheel().run(FlyWheelSetpoint.IDLE.getVelocity())
              : stopFlyWheel();
    }

    /**
     * {@link Command} that spins the flywheel to the given velocity.
     *
     * @param velocity the angular velocity goal the flywheel will spin up to.
     * @return a {@link Command} that spins the flywheel to the given velocity.
     */
    public Command setVelocity(AngularVelocity velocity) {
      return getFlyWheel().run(velocity);
    }

    /**
     * {@link Command} that spins the flywheel to the given velocity.
     *
     * @param setpoint the {@link FlyWheelSetpoint} the flywheel will spin up to.
     * @return a {@link Command} that spins the flywheel to the given velocity.
     */
    public Command setVelocity(FlyWheelSetpoint setpoint) {
      return getFlyWheel().run(setpoint.getVelocity());
    }

    /**
     * {@link Command} that spins the flywheel to a constantly changing given velocity supplier.
     *
     * @param velocityToFollow the constantly changing angular velocity goal the flywheel will spin up to.
     * @return a {@link Command} that spins the flywheel to a constantly changing given velocity supplier.
     */
    public Command followVelocity(Supplier<AngularVelocity> velocityToFollow) {
      return getFlyWheel().run(velocityToFollow);
    }
  }

  /// Final YAMS FlyWheel Mechanism to use as the flywheel.
  private final FlyWheel flywheel;

  /**
   * FlyWheel Mechanism made using a YAMS {@link FlyWheel} mechanism. <p>
   * Inner static classes hold everything.
   */
  public FlyWheelMechanism() {
    // Create a vendor specific SparkMax object with our motor constants.
    SparkMax spark = new SparkMax(CAN_PORT, CAN_ID, SparkLowLevel.MotorType.kBrushless);
    // Apply the SMC config from Constants
    SmartMotorControllerConfig cfg = new SmartMotorControllerConfig(this)
            .withWheelMomentOfInertia(FLYWHEEL_DIAMETER, FLYWHEEL_MASS)
            .withVoltageCompensation(IDEAL_VOLTAGE)
            .withGearing(GEARING)
            .withZeroPower(IDLE_MODE)
            .withTelemetry("motor", GLOBAL_VERBOSITY)
            .withStatorCurrentLimit(CURRENT_LIMIT)
            .withMotorInverted(IS_INVERTED)
            .withClosedLoopRampRate(RAMP_RATE)
            .withOpenLoopRampRate(RAMP_RATE);
    setControlType(cfg); // Auto update tuning control type from constants on build.
    // Create the YAMS SMC Object
    SmartMotorController smc = new SparkWrapper(spark, DC_MOTOR, cfg);
    // Make a position config from constants
    MechanismPositionConfig position = new MechanismPositionConfig()
            .withMaxRobotHeight(MAX_ROBOT_HEIGHT)
            .withMaxRobotLength(MAX_ROBOT_WIDTH)
            .withRelativePosition(FLYWHEEL_POSITION);
    // Add final config constants
    FlyWheelConfig mCfg = new FlyWheelConfig()
            .withDiameter(FLYWHEEL_DIAMETER)
            .withTelemetry(TELEMETRY_NAME, GLOBAL_VERBOSITY)
            .withMechanismPositionConfig(position);
    // Make the final flywheel mechanism.
    flywheel = new FlyWheel(mCfg, smc);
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
   * Gets the YAMS {@link FlyWheel} object used for the FlyWheel.
   *
   * @return the FlyWheel's {@link FlyWheel}.
   */
  public FlyWheel getFlyWheel() {
    return flywheel;
  }

  /**
   * Checks whether the flywheel is within tolerance of the given goal.
   *
   * @param goal the {@link AngularVelocity} goal of the flywheel.
   * @return whether the flywheel is ready.
   */
  public boolean isReady(AngularVelocity goal) {
    return flywheel.isNear(goal, VELOCITY_TOLERANCE);
  }

  /**
   * Checks whether the flywheel is within tolerance of the given goal.
   *
   * @param goal the {@link FlyWheelSetpoint} goal of the flywheel.
   * @return whether the flywheel is ready.
   */
  public boolean isReady(FlyWheelSetpoint goal) {
    return flywheel.isNear(goal.getVelocity(), VELOCITY_TOLERANCE);
  }

  /**
   * Gets the 3D Pose used to visualize the Mech3d FlyWheel.
   *
   * @return the flywheel's {@link Pose3d} for visualization.
   */
  public Pose3d getMech3dPose() {
    return new Pose3d(FLYWHEEL_POSITION,
            new Rotation3d(
                    Degrees.zero(),
                    Degrees.zero(),
                    Degrees.zero())); // FlyWheel pose is unused for now.
  }

  /**
   * Called in Robot.robotPeriodic() loop.
   */
  public void periodic() {
    flywheel.updateTelemetry(); // Updates telemetry data constantly.
  }

  /**
   * Called in Robot.robotPeriodic() loop,
   * with an "if (sim)" check.
   */
  public void simulationPeriodic() {
    flywheel.simIterate(); // Must be called to simulate the robot, but ONLY during sim.
  }
}