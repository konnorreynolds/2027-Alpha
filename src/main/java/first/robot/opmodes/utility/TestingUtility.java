package first.robot.opmodes.utility;

import first.robot.Robot;
import first.robot.mechanisms.FlywheelMechanism.Constants.ControlConstants.*;
import first.robot.mechanisms.HoodMechanism.Constants.ControlConstants.*;
import first.robot.mechanisms.RackMechanism.Constants.ControlConstants.*;
import first.robot.opmodes.Bindings;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

@Utility
public class TestingUtility implements OpMode {
    private final Bindings bindings;

    public TestingUtility(Robot robot) {
        this.bindings = new Bindings(robot);
        // Set up our controller here
        final CommandXboxController controller = new CommandXboxController(0);
        // Map our default drive
        Bindings.Driving.fullXboxDrive(robot, controller);
        // Set the default drive command to use the InputStream set with .basicXboxDrive().
        robot.drive.setDefaultCommand(robot.drive.driveInputStream());
        controller.a().whileTrue(robot.indexer.runIndexer(1));

        bindings.rackBindings.setPosition(RackSetpoint.EXTENDED, controller.dpadUp());
        bindings.rackBindings.setPosition(RackSetpoint.RETRACTED, controller.dpadDown());

        robot.flywheel.setDefaultCommand(bindings.flywheelBindings.commands.idleFlywheel());
        bindings.flywheelBindings.setVelocity(FlyWheelSetpoint.HIGH, controller.y());

        robot.hood.setDefaultCommand(bindings.hoodBindings.commands.idleHood());
        bindings.hoodBindings.setHood(HoodSetpoint.HIGH, controller.a());
    }

    /**
     *
     * var controller = robot.xboxController;
     *         robot.drive.setInputStream(SwerveInputStream.of(
     *                         robot.drive.getSwerveDrive(),
     *                         () -> -controller.getLeftY(),
     *                         () -> -controller.getLeftX(),
     *                         () -> -controller.getRightX())
     *                 .withDeadband(0.05)
     *                 .withCubeTranslationControllerAxis()
     *                 .withAllianceRelativeControl()
     *                 .withTelemetry("Driver", TelemetryVerbosity.HIGH));
     *
     *         // Opmode-scoped default command and bindings: they only exist while this teleop runs.
     *         robot.drive.setDefaultCommand(robot.drive.driveInputStream());
     *         TeleopBindings.bindMechanisms(robot);
     *
     * */
}
