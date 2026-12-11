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
import static first.robot.mechanisms.IntakeMechanism.Constants.*;
import static first.robot.mechanisms.IntakeMechanism.Constants.ControlConstants.POWERED_IDLE;
import static first.robot.mechanisms.IntakeMechanism.Constants.PhysicalProperties.*;
import static first.robot.mechanisms.IntakeMechanism.Constants.Tuning.*;
import static first.robot.mechanisms.IntakeMechanism.Constants.Tuning.MotionProfiling.*;
import static org.wpilib.units.Units.*;

// Inner Classes Formatted as shown below
//
// Intake Mechanism
//   ├── Constants (Main Variables like CAN ID)
//          ├── ControlConstants (IntakeSetpoints)
//          ├── PhysicalProperties (Diameter, Weight)
//          └── Tuning (PIDF, ADRC, Motion Profiling)
//   ├── Bindings (Premade input bindings)
//   ├── Commands (Premade Commands)
//   └── YAMS Constructor (The mechanism class using YAMS)

/**
 * Intake Mechanism made using a YAMS {@link FlyWheel} mechanism. <p>
 * Inner static classes hold everything.
 */
@SuppressWarnings("UnusedReturnValue")
public class IntakeMechanism implements Mechanism {
  /**
   * Intake Mechanism Constants <br>
   * A NEO with SparkMax.
   */
  public static final class Constants {
    /// Telemetry Name to use.
    public static final String TELEMETRY_NAME = "Intake";
    /// SystemCore CAN port to use.
    public static final CANPort CAN_PORT = CANPort.CAN_D0;
    /// The motor's CAN ID.
    public static final int CAN_ID = 11;
    /// DCMotor motor model representing the mechanism motor.
    public static final DCMotor DC_MOTOR = DCMotor.getNEO(1);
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

    /// Various control constants like setpoints.
    public static final class ControlConstants {
      /// How accurate the velocity should be to the setpoint before it's considered accurate enough to continue.
      public static final AngularVelocity VELOCITY_TOLERANCE = RotationsPerSecond.of(10);
      /// Whether to power the mechanism when idling. Used when it should idle at IntakeSetpoint.IDLE instead of stopping the motor.
      public static final boolean POWERED_IDLE = false;

      /// IntakeSetpoint enum for easy intake velocity handling.
      public enum IntakeSetpoint {
        /// Idle intake speed when no goal is given
        IDLE(RotationsPerSecond.of(0)),
        /// Low intake velocity
        LOW(RotationsPerSecond.of(10)),
        /// Typical intake velocity
        INTAKE(RotationsPerSecond.of(16)),

        EJECT(RotationsPerSecond.of(-20));

        /// The corresponding setpoint as the given {@link AngularVelocity}.
        private final AngularVelocity angularVelocity;

        /**
         * IntakeSetpoint constructor to hold and convert setpoint angles.
         *
         * @param setpoint the intake's angle to correlate with this setpoint.
         */
        IntakeSetpoint(AngularVelocity setpoint) {
          // Save the given setpoint.
          this.angularVelocity = setpoint;
        }

        /**
         * Gets this {@link IntakeSetpoint}'s intake {@link Angle}.
         *
         * @return the intake {@link Angle} for this {@link IntakeSetpoint}.
         */
        public AngularVelocity getVelocity() {
          return angularVelocity;
        }
      }
    }

    /// Mechanical Properties of the Mechanism.
    public static final class PhysicalProperties {
      /// Weight of the intake mechanism parts that spins.
      public static final Mass INTAKE_MASS = Pounds.of(2.5);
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
              20, // Proportional
              0,  // Integral
              0.01); // Derivative
      /// FeedForward, the extra voltages required to overcome specific forces.
      public static final SimpleMotorFeedforward FEED_FORWARD = new SimpleMotorFeedforward(
              0.0, // kS - The voltage required to overcome static friction of the mechanism.
              0.0, // kV - The extra volts per velocity required to keep the mechanism spinning consistently.
              0.0); // kA - The extra volts per acceleration required to spin the mechanism up or down.

      /// Exponential/Trapezoidal Motion Profiling {@link ControlType} Constraints.
      /// REQUIRES PIDF Controller
      public static final class MotionProfiling {
        /// Max Control Voltage when using closed loop control.
        public static final Voltage MAX_CONTROL_VOLTAGE = Volts.of(12);
        /// Max Angular Velocity when using closed loop control.
        public static final AngularVelocity MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(180);
        /// Max Angular Acceleration when using closed loop control.
        public static final AngularAcceleration MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(360);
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

  /// Intake Mechanism Bindings.
  public static final class Bindings {
    /// The Main {@link Robot} class used to access all public subclasses.
    private final Robot robot;
    /// The Intake Commands used to create bindings.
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
      this.commands = new Commands(robot.intake);
    }

    /**
     * Small shortcut method to get the intake in less text.
     * @return the YAMS {@link FlyWheel} being used as the intake.
     */
    private FlyWheel getIntake() {
      return robot.intake.getIntake();
    }

    /**
     * {@link Command} that spins up the intake to the given {@link Constants.ControlConstants.IntakeSetpoint}.
     *
     * @param setpoint the {@link Constants.ControlConstants.IntakeSetpoint} the intake will spin up to.
     * @param binding the {@link Trigger} to bind to.
     * @return this {@link Bindings} instance, for chaining.
     */
    public Bindings setVelocity(Constants.ControlConstants.IntakeSetpoint setpoint, Trigger binding) {
      binding
              .whileTrue(commands.setVelocity(setpoint))
              .onFalse(commands.stopIntake());
      return this;
    }
  }

  /// Intake Mechanism {@link Command}s used in binding Controls.
  public static final class Commands {
    private final IntakeMechanism intakeMechanism;

    /**
     * Commands constructor, each call reconstructs a new instance.
     * <p>
     * Typically used later like:
     * <pre>{@code
     *  private final Intake.Commands intakeCommands = new Intake.Commands(robot.intake);
     * }</pre>
     * <p>
     *
     * @param intakeMechanism the Main {@link IntakeMechanism} class to register with.
     */
    public Commands(IntakeMechanism intakeMechanism) {
      this.intakeMechanism = intakeMechanism;
    }

    /**
     * Small shortcut method to get the intake in less text.
     * @return the YAMS {@link FlyWheel} being used as the intake.
     */
    private FlyWheel getIntake() {
      return intakeMechanism.getIntake();
    }

    /**
     * {@link Command} that stops all voltage to the intake.
     *
     * @return a {@link Command} to stop the intake.
     */
    public Command stopIntake() {
      return getIntake().setVoltage(Volts.of(0));
    }

    /**
     * {@link Command} that spins the intake to the IDLE speed, typically 0.
     * <p> or calls stopIntake() depending on POWERED_IDLE constant.
     * <p>
     *
     * Typically used when the intake does not have a goal.
     *
     * @return a {@link Command} to idle the intake.
     */
    public Command idleIntake() {
      return POWERED_IDLE
              ? getIntake().run(Constants.ControlConstants.IntakeSetpoint.IDLE.getVelocity())
              : stopIntake();
    }

    /**
     * {@link Command} that spins the intake to the given velocity.
     *
     * @param velocity the angular velocity goal the intake will spin up to.
     * @return a {@link Command} that spins the intake to the given velocity.
     */
    public Command setVelocity(AngularVelocity velocity) {
      return getIntake().run(velocity);
    }

    /**
     * {@link Command} that spins the intake to the given velocity.
     *
     * @param setpoint the {@link Constants.ControlConstants.IntakeSetpoint} the intake will spin up to.
     * @return a {@link Command} that spins the intake to the given velocity.
     */
    public Command setVelocity(Constants.ControlConstants.IntakeSetpoint setpoint) {
      return getIntake().run(setpoint.getVelocity());
    }

    /**
     * {@link Command} that spins the intake to a constantly changing given velocity supplier.
     *
     * @param velocityToFollow the constantly changing angular velocity goal the intake will spin up to.
     * @return a {@link Command} that spins the intake to a constantly changing given velocity supplier.
     */
    public Command followVelocity(Supplier<AngularVelocity> velocityToFollow) {
      return getIntake().run(velocityToFollow);
    }
  }

  /// Final YAMS Intake Mechanism to use as the intake.
  private final FlyWheel intake;

  /**
   * Intake Mechanism made using a YAMS {@link FlyWheel} mechanism. <p>
   * Inner static classes hold everything.
   */
  public IntakeMechanism() {
    // Create a vendor specific SparkMax object with our motor constants.
    SparkMax spark = new SparkMax(CAN_PORT, CAN_ID, SparkLowLevel.MotorType.kBrushless);
    // Apply the SMC config from Constants
    SmartMotorControllerConfig cfg = new SmartMotorControllerConfig(this)
            .withWheelMomentOfInertia(INTAKE_DIAMETER, INTAKE_MASS)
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
            .withRelativePosition(INTAKE_POSITION);
    // Add final config constants
    FlyWheelConfig mCfg = new FlyWheelConfig()
            .withDiameter(INTAKE_DIAMETER)
            .withTelemetry(TELEMETRY_NAME, GLOBAL_VERBOSITY)
            .withMechanismPositionConfig(position);
    // Make the final intake mechanism.
    intake = new FlyWheel(mCfg, smc);
  }

  /**
   * Sets the {@link Tuning.ControlType} based on constants at build.
   *
   * @param cfg the {@link SmartMotorControllerConfig} to modify.
   */
  private void setControlType(SmartMotorControllerConfig cfg) {
    switch (controlType) {
      // Active Disturbance Rejection Control Setup, Ignores Motion Profiles.
      case ADRC -> cfg
              .withADRCController(new ADRCConfig()
                      .withSystemOrder(ADRCConfig.SystemOrder.SECOND)
                      .withB0(Tuning.ADRC.B0_GAIN)
                      .withSettlingTime(Tuning.ADRC.SETTLING_TIME));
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
   * Gets the YAMS {@link FlyWheel} object used for the Intake.
   *
   * @return the Intake's {@link FlyWheel}.
   */
  public FlyWheel getIntake() {
    return intake;
  }

  /**
   * Gets the 3D Pose used to visualize the Mech3d Intake.
   *
   * @return the intake's {@link Pose3d} for visualization.
   */
  public Pose3d getMech3dPose() {
    return new Pose3d(INTAKE_POSITION,
            new Rotation3d(
                    Degrees.zero(),
                    Degrees.zero(),
                    Degrees.zero())); // Intake pose is unused for now.
  }

  /**
   * Called in Robot.robotPeriodic() loop.
   */
  public void periodic() {
    intake.updateTelemetry(); // Updates telemetry data constantly.
  }

  /**
   * Called in Robot.robotPeriodic() loop,
   * with an "if (sim)" check.
   */
  public void simulationPeriodic() {
    intake.simIterate(); // Must be called to simulate the robot, but ONLY during sim.
  }
}
