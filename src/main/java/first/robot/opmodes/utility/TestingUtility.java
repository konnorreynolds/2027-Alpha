package first.robot.opmodes.utility;

import first.robot.Robot;
import first.robot.mechanisms.FlyWheelMechanism.Constants.ControlConstants.FlyWheelSetpoint;
import first.robot.mechanisms.HoodMechanism.Constants.ControlConstants.HoodSetpoint;
import first.robot.mechanisms.RackMechanism.Constants.ControlConstants.RackSetpoint;
import first.robot.opmodes.GlobalBindings;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

@Utility
public class TestingUtility implements OpMode {
    private final GlobalBindings bindings;

    public TestingUtility(Robot robot) {
        this.bindings = new GlobalBindings(robot);
        // Set up our controller here
        final CommandXboxController controller = new CommandXboxController(0);
        // Map our default drive
        bindings.swerve.fullXboxDrive(controller);
        // Set the default drive command to use the InputStream set with .basicXboxDrive().
        robot.drive.setDefaultCommand(robot.drive.driveInputStream());

        bindings.idle.defaultIdle();

        bindings.fuelControl.intake(controller.leftTrigger());
        bindings.scoring.scoreLow(controller.rightTrigger());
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
