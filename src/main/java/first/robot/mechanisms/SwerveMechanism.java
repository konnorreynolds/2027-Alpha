package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Filesystem;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import swervelib.commands3.SwerveParser;
import yams.commands3.config.SwerveDriveConfig;
import yams.commands3.swerve.SwerveDrive;
import yams.commands3.swerve.SwerveInputStream;
import yams.commands3.telemetry.SwerveInputStreamTelemetry;
import yams.core.telemetry.SwerveDriveTelemetryConfig;

import java.io.File;

import static first.robot.GlobalConstants.GLOBAL_VERBOSITY;
import static first.robot.GlobalConstants.SwerveConstants;
import static first.robot.GlobalConstants.SwerveConstants.DRIVE_TO_POSE_PID;
import static first.robot.GlobalConstants.SwerveConstants.TELEMETRY_NAME;
import static org.wpilib.units.Units.Inches;

/**
 * Swerve drive built by YAGSL from the JSON configuration in {@code deploy/swerve/base}, as a Commands v3
 * {@link Mechanism}.
 */
public class SwerveMechanism implements Mechanism
{
  /// Swerve Drive object
  private final SwerveDrive drive;
  /** Active driver input, set by the teleop opmode. */
  private SwerveInputStream inputStream;

  /// Custom IMU setup for 2027 Alpha running on Roborio with Navx2
  //private final AHRS navx = new AHRS(AHRS.NavXComType.kMXP_SPI); // Early 2027 build made with Claude AI, user discretion advised.

  /**
   * Parse the YAGSL configuration and create the swerve drive.
   */
  public SwerveMechanism()
  {
    var cfg = new SwerveDriveConfig()
            .withStartingPose(new Pose2d(3, 3, Rotation2d.ZERO)) // Robot pose at the start of simulation.
            .withMechanism(this) // Mechanism class to attach to.
            .withCenterOfRotation(Inches.of(3), Inches.of(-6)) // Center of Rotation offset.
            .withModuleStateOptimization(true) // Module Optimization
            .withTranslationController(DRIVE_TO_POSE_PID.getFirst())
            // YAMS stops any module asked for less than 0.1 m/s (its default module velocity deadband), so a weak
            // rotation gain leaves a heading error it can never close. At kP = 3 that dead zone is under 4.5 degrees,
            // inside driveToPose's 5 degree tolerance.
            .withRotationController(DRIVE_TO_POSE_PID.getSecond())
            .withTelemetry(TELEMETRY_NAME, new SwerveDriveTelemetryConfig(GLOBAL_VERBOSITY));
            //.withGyro(this::getNAVXRotation3d); // Custom NAVX2 IMU for 2027 "_"

     // Parse the config from deploy folder with the config.
    drive = SwerveParser.createSwerveDrive(new File(Filesystem.getDeployDirectory(), "swerve"), cfg);
    // Use SwerveParser.createSwerveDriveDevices(file, cfg) instead to also get the raw vendor devices (motor controllers, encoders, and the gyro) YAGSL created.
  }

//  /**
//   * Get the NavX's 3D orientation from raw.
//   *
//   * @return {@link Rotation3d} of the gyro.
//   */
//  private Rotation3d getNAVXRotation3d() {
//    return new Rotation3d(
//            Degrees.of(navx.getRoll()),
//            Degrees.of(navx.getPitch()),
//            Degrees.of(navx.getYaw()));
//  }

  /**
   * Get the underlying YAMS {@link SwerveDrive}.
   *
   * @return The swerve drive.
   */
  public SwerveDrive getDrive()
  {
    return drive;
  }

  /**
   * Drive with the active {@link SwerveInputStream}. A stream set while this runs takes effect on the next loop. Runs
   * until canceled.
   *
   * @return {@link Command} that drives the robot.
   */
  public Command driveInputStream() {
    return run(coroutine -> {
      while (true) {
        drive.setFieldRelativeChassisSpeeds(inputStream.get());
        coroutine.yield();
      }
    }).named("Swerve Drive Input Stream");
  }

  /**
   * Set the active driver input.
   *
   * @param inputStream Field relative {@link SwerveInputStream} driven by {@link #driveInputStream()}.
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
   * Toggles the robot drive centricity based on the current centricity.
   * IE; Field/Robot Centric
   *
   * @return a CommandsV3 {@link Command};
   */
  public Command toggleCentricity() {
    return Command.noRequirements(coroutine ->
        inputStream.setAllianceRelativeEnabled(!inputStream.isAllianceRelativeEnabled())).named("Toggle Centricity");
  }

  /**
   * Sets the speed translation to the given factor.
   *
   * @return a CommandsV3 {@link Command}
   */
  public Command scaleSpeed(double tScale, double rScale) {
    return Command.noRequirements(coroutine -> {
      inputStream.setTranslationAxisScale(tScale);
      inputStream.setOmegaAxisScale(rScale);
            }).named("Scale Speed");
  }

  /**
   * Lock the swerve drive wheels in an X pattern so the robot is difficult to push.
   *
   * @return {@link Command} that locks the wheels in place until canceled.
   */
  public Command lockPose()
  {
    return run(coroutine -> {
      while (true)
      {
        drive.lockPose();
        coroutine.yield();
      }
    }).named("Lock Pose");
  }

  /**
   * Drive straight to the given pose with YAMS' {@link SwerveDrive#driveToPose(Pose2d, Distance, Angle)}, using the
   * translation and rotation PID controllers from the {@link SwerveDriveConfig}. There is no path planning (Commands
   * v3 has no PathPlanner support), so nothing steers it around obstacles.
   *
   * @param pose {@link Pose2d} to drive to. Field relative, blue-origin where 0deg is facing towards RED alliance.
   * @return {@link Command} that drives to the pose, ending once it is within 2in and 5deg of it.
   */
  public Command driveToPose(Pose2d pose)
  {
    return drive.driveToPose(pose, SwerveConstants.DRIVE_TO_POSE_TOLERANCE.getFirst(), SwerveConstants.DRIVE_TO_POSE_TOLERANCE.getSecond());
  }

  /**
   * Zero the gyro, resetting the robot's heading to face away from the driver station (0deg, red alliance side).
   *
   * @return {@link Command} that zeroes the gyro.
   */
  public Command zeroGyro()
  {
    return run(coroutine -> drive.zeroGyro()).named("Zero Gyro");
  }

  /**
   * Gets the measured pose (position and rotation) of the robot, as reported by odometry.
   *
   * @return The robot's pose.
   */
  public Pose2d getPose()
  {
    return drive.getPose();
  }

  /**
   * Get the {@link Field2d} used to display the robot's pose.
   *
   * @return {@link Field2d} of the drive.
   */
  public Field2d getField2d()
  {
    return drive.getField2d();
  }


  /**
   * Get the current heading of the robot, as reported by the gyro.
   *
   * @return {@link Rotation2d} of the robot's heading.
   */
  public Rotation2d getHeading()
  {
    return drive.getGyroRotation3d().toRotation2d();
  }

  /**
   * Get the gyro's 3D orientation.
   *
   * @return {@link Rotation3d} of the gyro.
   */
  public Rotation3d getGyroRotation3d()
  {
    return drive.getGyroRotation3d();
  }

  /**
   * Update odometry and telemetry. Call every loop; Commands v3 mechanisms have no periodic() hook of their own.
   */
  public void periodic()
  {
    drive.updateTelemetry();
  }

  /**
   * Step the swerve drive simulation. Call every loop in simulation.
   */
  public void simulationPeriodic()
  {
    drive.simIterate();
  }
}