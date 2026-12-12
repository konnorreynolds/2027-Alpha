package first.robot.mechanisms;

import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Filesystem;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.util.Pair;
import swervelib.commands3.SwerveParser;
import yams.commands3.config.SwerveDriveConfig;
import yams.commands3.mechanisms.Elevator;
import yams.commands3.swerve.SwerveDrive;
import yams.commands3.swerve.SwerveInputStream;
import yams.commands3.telemetry.SwerveInputStreamTelemetry;
import yams.core.telemetry.SwerveDriveTelemetryConfig;
import yams.core.telemetry.enums.TelemetryVerbosity;

import java.io.File;

import static first.robot.GlobalConstants.GLOBAL_VERBOSITY;
import static first.robot.mechanisms.SwerveMechanism.Constants.ControlConstants.DRIVE_TO_POSE_TOLERANCE;
import static first.robot.mechanisms.SwerveMechanism.Constants.TELEMETRY_NAME;
import static first.robot.mechanisms.SwerveMechanism.Constants.Tuning.DRIVE_TO_POSE_PID;
import static org.wpilib.units.Units.Degree;
import static org.wpilib.units.Units.Inches;


// Inner Classes Formatted as shown below
//
// Swerve Mechanism
//   ├── Constants (Main Variables like Telemetry Name)
//          ├── ControlConstants (SwerveSetpoints)
//          └── Tuning (PID)
//   ├── Bindings (Premade input bindings)
//   ├── Commands (Premade Commands)
//   └── YAGSL Constructor (The mechanism class using YAGSL Parsing)

/**
 * Swerve built by YAGSL from the JSON configuration in {@code deploy/swerve/}, as a Commands v3
 * {@link Mechanism}.
 */
@SuppressWarnings("UnusedReturnValue")
public class SwerveMechanism implements Mechanism {
  /**
   * Swerve Drive Mechanism Constants <br>
   * MK4i NEO Setup using YAGSL Parser. <br>
   * Other constants stored in "src/main/deploy/swerve/" <br>
   * JSON files for YAGSL.
   */
  public static final class Constants {
    /// Telemetry name to use.
    public static final String TELEMETRY_NAME = "Swerve";

    /// Various control constants like swerveSetpoints.
    public static final class ControlConstants {
      /// Acceptable error allowed when auto driving to a pose.
      public static final Pair<Distance, Angle> DRIVE_TO_POSE_TOLERANCE = Pair.of(
              Inches.of(4), // Allowable Distance Error
              Degree.of(5)); // Allowable Angle Error

      /// SwerveSetpoint enum for easy pose handling.
      public enum SwerveSetpoint {
        /// Idle swerve distance when no goal is given
        HOME(Pose2d.ZERO);

        /// The corresponding swerveSetpoint as the given {@link AngularVelocity}.
        private final Pose2d pose;

        /**
         * SwerveSetpoint constructor to hold and convert SwerveSetpoint poses.
         *
         * @param poseSetpoint the swerve's {@link Pose2d} to correlate with this SwerveSetpoint.
         */
        SwerveSetpoint(Pose2d poseSetpoint) {
          // Save the given swerveSetpoint.
          this.pose = poseSetpoint;
        }

        /**
         * Gets this {@link ControlConstants.SwerveSetpoint}'s swerve {@link Pose2d}.
         *
         * @return the swerve {@link Pose2d} for this {@link ControlConstants.SwerveSetpoint}.
         */
        public Pose2d getPose() {
          return pose;
        }
      }
    }

    public static final class Tuning {
      /// PID Controllers used with YAMS DriveToPose. [Translation, Rotation].
      public static final Pair<PIDController, PIDController> DRIVE_TO_POSE_PID = Pair.of(
              new PIDController(4, 0, 0), // Drive to Pose Translation PID
              new PIDController(3, 0, 0)); // Drive to Pose Rotation PID.
    }
  }

  /// Swerve Mechanism Bindings.
  public static final class Bindings {
    /// The Main {@link Robot} class used to access all public subclasses.
    private final Robot robot;
    /// The Swerve Commands used to create bindings.
    public final SwerveMechanism.Commands commands;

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
      this.commands = new SwerveMechanism.Commands(robot.swerve);
      robot.swerve.setDefaultCommand(commands.runInputStream()); // Set default command to run the input stream.
    }

    /**
     * Small shortcut method to get the swerve in less text.
     * @return the YAMS {@link Elevator} being used as the swerve.
     */
    private SwerveDrive getSwerve() {
      return robot.swerve.getSwerve();
    }

    /**
     * Maps Basic Xbox driver controls to the given controller.
     * <p>
     * Left Stick - Translation <br>
     * Right Stick X - Rotation <br>
     * Start - Toggle Centricity <br>
     * Left Bumper - Slow Speed <br>
     * Right Bumper - Boost Speed <br>
     *
     * @param controller The Xbox Controller to map to.
     * @param normalTranslation default translation speed scalar. [0, 1]
     * @param normalRotation default rotation speed scalar. [0, 1]
     * @param slowTranslation  slow translation speed scalar. [0, 1]
     * @param slowRotation slow rotation speed scalar. [0, 1]
     * @param boostTranslation boost translation speed scalar. [0, 1]
     * @param boostRotation boost rotation speed scalar. [0, 1]
     */
    public void fullXboxDrive(CommandXboxController controller,
                              double normalTranslation, double normalRotation,
                              double slowTranslation, double slowRotation,
                              double boostTranslation, double boostRotation) {
      basicXboxDrive(controller, normalTranslation, normalRotation);
      // When start is pressed toggle centricity
      controller.menu().onTrue(commands.toggleCentricity());
      // When left bumper is held slow speed scaling, resetting when released.
      changeSpeed(controller.leftBumper(), normalTranslation, normalRotation, slowTranslation, slowRotation);
      // When right bumper is held boost speed scaling, resetting when released.
      changeSpeed(controller.rightBumper(), normalTranslation, normalRotation, boostTranslation, boostRotation);
    }

    /**
     * Maps Full Xbox driver controls to the given controller.
     * <p>
     * Left Stick - Translation <br>
     * Right Stick X - Rotation <br>
     * Start - Toggle Centricity <br>
     * Left Bumper - Slow Speed <br>
     * Right Bumper - Boost Speed <br>
     *
     * @param controller The Xbox Controller to map to.
     */
    public void fullXboxDrive(CommandXboxController controller) {
      fullXboxDrive(controller, 0.8, 1, 0.5, 0.8, 1, 1);
    }

    /**
     * Maps Just Xbox driver controls to the given controller.
     * <p>
     * Left Stick - Translation <br>
     * Right Stick X - Rotation <br>
     *
     * @param controller The Xbox Controller to map to.
     * @param translationSpeed translation speed scalar. [0, 1]
     * @param rotationSpeed rotation speed scalar. [0, 1]
     */
    public void basicXboxDrive(CommandXboxController controller, double translationSpeed, double rotationSpeed) {
      robot.swerve.setInputStream(new SwerveInputStream(
              robot.swerve.getSwerve(),
              () -> -controller.getLeftY(),
              () -> -controller.getLeftX(),
              () -> -controller.getRightX())
              .withDeadband(0.05)
              .withTelemetry("Basic Xbox Drive", TelemetryVerbosity.HIGH));
      // Set Normal speed input scaling.
      robot.swerve.getInputStream().setOmegaAxisScale(translationSpeed);
      robot.swerve.getInputStream().setTranslationAxisScale(rotationSpeed);
    }

    /**
     * Changes the robot drive speed while the given button is held, returning to the given scalar when done.
     *
     * @param button The button {@link Trigger} to map to.
     * @param normalTranslation translation speed scalar to go back to. [0, 1]
     * @param normalRotation rotation speed scalar to go back to. [0, 1]
     * @param newTranslation new translation speed scalar. [0, 1]
     * @param newRotation new rotation speed scalar. [0, 1]
     */
    public void changeSpeed(Trigger button, double normalTranslation, double normalRotation, double newTranslation, double newRotation) {
      button.whileTrue(commands.scaleSpeed(newTranslation, newRotation))
              .onFalse(commands.scaleSpeed(normalTranslation, normalRotation));
    }

  }

  /// Swerve Mechanism {@link Command}s used in binding Controls.
  public static final class Commands {
    private final SwerveMechanism swerveMechanism;

    /**
     * Commands constructor, each call reconstructs a new instance.
     * <p>
     * Typically used later like:
     * <pre>{@code
     *  private final Swerve.Commands swerveCommands = new Swerve.Commands(robot.swerve);
     * }</pre>
     * <p>
     *
     * @param swerveMechanism the Main {@link SwerveMechanism} class to register with.
     */
    public Commands(SwerveMechanism swerveMechanism) {
      this.swerveMechanism = swerveMechanism;
    }

    /**
     * Gets the current {@link SwerveInputStream} from the {@link SwerveMechanism}.
     * @return the current {@link SwerveInputStream}
     */
    private SwerveInputStream getInputStream() {
      return swerveMechanism.getInputStream();
    }

    /**
     * Small shortcut method to get the swerve in less text.
     * @return the YAGSL {@link SwerveDrive} being used as the swerve.
     */
    private SwerveDrive getSwerve() {
      return swerveMechanism.getSwerve();
    }

    /**
     * {@link Command} that stops all voltage to the swerve.
     *
     * @return a {@link Command} to stop the swerve.
     */
    public Command stopSwerve() {
      return getSwerve().drive(() -> new ChassisVelocities(0, 0, 0));
    }

    /**
     * Drive with the active {@link SwerveInputStream}. A stream set while this runs takes effect on the next loop. Runs
     * until canceled.
     *
     * @return {@link Command} that drives the robot.
     */
    public Command runInputStream() {
      return swerveMechanism.runRepeatedly(() -> getSwerve().setFieldRelativeChassisSpeeds(getInputStream().get())).whenCanceled(this::stopSwerve)
              .named("Swerve Drive Input Stream");
    }

    /**
     * Toggles the robot swerve centricity based on the current centricity.
     * IE; Field/Robot Centric
     *
     * @return a CommandsV3 {@link Command};
     */
    public Command toggleCentricity() {
      return Command.noRequirements(coroutine ->
              getInputStream().setAllianceRelativeEnabled(!getInputStream().isAllianceRelativeEnabled())).named("Toggle Centricity");
    }

    /**
     * Sets the speed translation to the given factor.
     *
     * @return a CommandsV3 {@link Command}
     */
    public Command scaleSpeed(double tScale, double rScale) {
      return Command.noRequirements(coroutine -> {
        getInputStream().setTranslationAxisScale(tScale);
        getInputStream().setOmegaAxisScale(rScale);
      }).named("Scale Speed");
    }

    /**
     * Lock the swerve wheels in an X pattern so the robot is difficult to push.
     *
     * @return {@link Command} that locks the wheels in place until canceled.
     */
    public Command lockPose()
    {
      return swerveMechanism.runRepeatedly(getSwerve()::lockPose).named("Lock Pose");
    }

    /**
     * Drive straight to the given pose with YAMS' {@link SwerveDrive#driveToPose(Pose2d, Distance, Angle)}, using the
     * translation and rotation PID controllers from the {@link SwerveDriveConfig}. There is no path planning (Commands
     * v3 has no PathPlanner support), so nothing steers it around obstacles.
     *
     * @param pose {@link Pose2d} to swerve to. Field relative, blue-origin where 0deg is facing towards RED alliance.
     * @return {@link Command} that drives to the pose, ending once it is within 2in and 5deg of it.
     */
    public Command swerveToPose(Pose2d pose)
    {
      return getSwerve().driveToPose(pose, DRIVE_TO_POSE_TOLERANCE.getFirst(), DRIVE_TO_POSE_TOLERANCE.getSecond());
    }

    /**
     * Zero the gyro, resetting the robot's heading to face away from the swerver station (0deg, red alliance side).
     *
     * @return {@link Command} that zeroes the gyro.
     */
    public Command zeroGyro()
    {
      return swerveMechanism.run(coroutine -> getSwerve().zeroOdometryHeading()).named("Zero Odometry Heading");
    }
  }
  
  
  /// Swerve Drive object
  private final SwerveDrive swerve;
  /** Active swerver input, set by the teleop opmode. */
  private SwerveInputStream inputStream;

  /**
   * Parse the YAGSL configuration and create the swerve.
   */
  public SwerveMechanism()
  {
    var cfg = new SwerveDriveConfig()
            .withStartingPose(new Pose2d(3, 3, Rotation2d.ZERO)) // Robot pose at the start of simulation.
            .withMechanism(this) // Mechanism class to attach to.
            .withCenterOfRotation(Inches.of(3), Inches.of(-6)) // Center of Rotation offset.
            .withModuleStateOptimization(true) // Module Optimization
            .withTranslationController(DRIVE_TO_POSE_PID.getFirst())
            // YAGSL stops any module asked for less than 0.1 m/s (its default module velocity deadband), so a weak
            // rotation gain leaves a heading error it can never close. At kP = 3 that dead zone is under 4.5 degrees,
            // inside swerveToPose's 5 degree tolerance.
            .withRotationController(DRIVE_TO_POSE_PID.getSecond())
            .withTelemetry(TELEMETRY_NAME, new SwerveDriveTelemetryConfig(GLOBAL_VERBOSITY));
            //.withGyro(this::getNAVXRotation3d); // Custom NAVX2 IMU for 2027 "_"

     // Parse the config from deploy folder with the config.
    swerve = SwerveParser.createSwerveDrive(new File(Filesystem.getDeployDirectory(), "swerve"), cfg);
    // Use SwerveParser.createSwerveDriveDevices(file, cfg) instead to also get the raw vendor devices (motor controllers, encoders, and the gyro) YAGSL created.
  }

  /**
   * Get the underlying YAMS {@link SwerveDrive}.
   *
   * @return The YAMS {@link SwerveDrive}.
   */
  public SwerveDrive getSwerve()
  {
    return swerve;
  }

  /**
   * Set the active driver input.
   *
   * @param inputStream Field relative {@link SwerveInputStream} swerven by {@link SwerveInputStream}.
   */
  public void setInputStream(SwerveInputStream inputStream) {
    // Stop publishing the replaced stream's telemetry, e.g. when another teleop opmode is selected.
    if (this.inputStream != null) {
      this.inputStream.getTelemetry().ifPresent(SwerveInputStreamTelemetry::close);
    }
    this.inputStream = inputStream;
  }

  /**
   * Gets the active input stream.
   *
   * @return the active {@link SwerveInputStream}.
   */
  public SwerveInputStream getInputStream() {
    return inputStream;
  }

  /**
   * Update odometry and telemetry. Call every loop; Commands v3 mechanisms have no periodic() hook of their own.
   */
  public void periodic()
  {
    swerve.updateTelemetry();
  }

  /**
   * Step the swerve simulation. Call every loop in simulation.
   */
  public void simulationPeriodic()
  {
    swerve.simIterate();
  }
}