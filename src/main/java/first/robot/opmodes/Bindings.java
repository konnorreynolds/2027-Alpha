package first.robot.opmodes;

import first.robot.Robot;
import first.robot.mechanisms.FlywheelMechanism;
import first.robot.mechanisms.HoodMechanism;
import first.robot.mechanisms.RackMechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import yams.commands3.swerve.SwerveInputStream;
import yams.core.telemetry.enums.TelemetryVerbosity;

public final class Bindings {
    private final Robot robot;

    public final FlywheelMechanism.Bindings flywheelBindings;
    public final HoodMechanism.Bindings hoodBindings;
    public final RackMechanism.Bindings rackBindings;

    /**
     * Bindings constructor, each call reconstructs a new instance.
     * This allows for instance based chaining.
     * <p>
     * Typically used like:
     * <pre>{@code
     *  hood.Bindings(robot)
     *      .idleHood(controller.b().whileTrue())
     *      .setHoodLow(controller.a().whileTrue());
     *
     * }</pre>
     * <p>
     *
     * @param robot the Main {@link Robot} class. Used to access all subclasses.
     */
    public Bindings(Robot robot) {
        this.robot = robot;
        this.flywheelBindings = new FlywheelMechanism.Bindings(robot);
        this.hoodBindings = new HoodMechanism.Bindings(robot);
        this.rackBindings = new RackMechanism.Bindings(robot);
    }

    public static final class Simulation {
        private Simulation() {
            throw new UnsupportedOperationException("This is a utility class!");
        }

        public static void resetField(Robot robot, Trigger button) {

        }

    }

    public static final class Indexing {
        private Indexing() {
            throw new UnsupportedOperationException("This is a utility class!");
        }

        /**
         * Uses several mechanisms to feed fuel into the flywheel. <br>
         * Doesn't spin the flywheel.
         *
         * @param robot
         * @param button
         */
        public static void feedFlyWheel(Robot robot, Trigger button) {

        }
    }

    public static final class Scoring {
        private Scoring() {
            throw new UnsupportedOperationException("This is a utility class!");
        }
    }

    public static final class Intaking {
        private Intaking() {
            throw new UnsupportedOperationException("This is a utility class!");
        }
    }

    public static final class Driving {
        private Driving() {
            throw new UnsupportedOperationException("This is a utility class!");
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
         * @param robot The main Robot class to be able to control the robot.
         * @param controller The Xbox Controller to map to.
         * @param normalTranslation default translation speed scalar. [0, 1]
         * @param normalRotation default rotation speed scalar. [0, 1]
         * @param slowTranslation  slow translation speed scalar. [0, 1]
         * @param slowRotation slow rotation speed scalar. [0, 1]
         * @param boostTranslation boost translation speed scalar. [0, 1]
         * @param boostRotation boost rotation speed scalar. [0, 1]
         */
        public static void fullXboxDrive(Robot robot, CommandXboxController controller,
                                         double normalTranslation, double normalRotation,
                                         double slowTranslation, double slowRotation,
                                         double boostTranslation, double boostRotation) {
            basicXboxDrive(robot, controller, normalTranslation, normalRotation);
            // When start is pressed toggle centricity
            controller.menu().onTrue(robot.drive.toggleCentricity());
            // When left bumper is held slow speed scaling, resetting when released.
            changeSpeed(robot, controller.leftBumper(), normalTranslation, normalRotation, slowTranslation, slowRotation);
            // When right bumper is held boost speed scaling, resetting when released.
            changeSpeed(robot, controller.rightBumper(), normalTranslation, normalRotation, boostTranslation, boostRotation);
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
         * @param robot The main Robot class to be able to control the robot.
         * @param controller The Xbox Controller to map to.
         */
        public static void fullXboxDrive(Robot robot, CommandXboxController controller) {
            fullXboxDrive(robot, controller, 0.8, 1, 0.5, 0.8, 1, 1);
        }

        /**
         * Maps Just Xbox driver controls to the given controller.
         * <p>
         * Left Stick - Translation <br>
         * Right Stick X - Rotation <br>
         *
         * @param robot The main Robot class to be able to control the robot.
         * @param controller The Xbox Controller to map to.
         * @param translationSpeed translation speed scalar. [0, 1]
         * @param rotationSpeed rotation speed scalar. [0, 1]
         */
        public static void basicXboxDrive(Robot robot, CommandXboxController controller, double translationSpeed, double rotationSpeed) {
            robot.drive.setInputStream(new SwerveInputStream(
                    robot.drive.getDrive(),
                    () -> -controller.getLeftY(),
                    () -> -controller.getLeftX(),
                    () -> -controller.getRightX())
                    .withDeadband(0.05)
                    .withTelemetry("Basic Xbox Drive", TelemetryVerbosity.HIGH));
            // Set Normal speed input scaling.
            robot.drive.getInputStream().setOmegaAxisScale(translationSpeed);
            robot.drive.getInputStream().setTranslationAxisScale(rotationSpeed);
        }

        /**
         * Changes the robot drive speed while the given button is held, returning to the given scalar when done.
         *
         * @param robot The main Robot class to be able to control the robot.
         * @param button The button {@link Trigger} to map to.
         * @param normalTranslation translation speed scalar to go back to. [0, 1]
         * @param normalRotation rotation speed scalar to go back to. [0, 1]
         * @param newTranslation new translation speed scalar. [0, 1]
         * @param newRotation new rotation speed scalar. [0, 1]
         */
        public static void changeSpeed(Robot robot, Trigger button, double normalTranslation, double normalRotation, double newTranslation, double newRotation) {
            button.whileTrue(robot.drive.scaleSpeed(newTranslation, newRotation))
                    .onFalse(robot.drive.scaleSpeed(normalTranslation, normalRotation));
        }
    }
}
