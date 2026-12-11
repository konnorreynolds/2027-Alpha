package first.robot.opmodes;

import first.robot.Robot;
import first.robot.mechanisms.*;
import first.robot.mechanisms.FlyWheelMechanism.Constants.ControlConstants.FlyWheelSetpoint;
import first.robot.mechanisms.HoodMechanism.Constants.ControlConstants.HoodSetpoint;
import first.robot.mechanisms.IndexerMechanism.Constants.ControlConstants.IndexerSetpoint;
import first.robot.mechanisms.IntakeMechanism.Constants.ControlConstants.IntakeSetpoint;
import first.robot.mechanisms.KickerMechanism.Constants.ControlConstants.KickerSetpoint;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import yams.commands3.swerve.SwerveInputStream;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * Global Control presets used in OpModes for easy control mapping.
 */
public final class GlobalBindings {
    private final Robot robot;

    public final FlyWheelMechanism.Bindings flywheel;
    public final HoodMechanism.Bindings hood;
    public final IndexerMechanism.Bindings indexer;
    public final IntakeMechanism.Bindings intake;
    public final KickerMechanism.Bindings kicker;
    public final RackMechanism.Bindings rack;
    //public final SwerveMechanism.Bindings swerve;

    public final Idle idle;
    public final Simulation sim;
    public final FuelControl fuelControl;
    public final Scoring scoring;
    public final Driving swerve;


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
    public GlobalBindings(Robot robot) {
        this.robot = robot;
        this.flywheel = new FlyWheelMechanism.Bindings(robot);
        this.hood = new HoodMechanism.Bindings(robot);
        this.indexer = new IndexerMechanism.Bindings(robot);
        this.intake = new IntakeMechanism.Bindings(robot);
        this.kicker = new KickerMechanism.Bindings(robot);
        this.rack = new RackMechanism.Bindings(robot);

        this.idle = new Idle(this);
        this.sim = new Simulation(this);
        this.fuelControl = new FuelControl(this);
        this.scoring = new Scoring(this);
        this.swerve = new Driving(this);
    }

    /// Idle controls, used to manage default command setups.
    public final class Idle {
        /// The parent GlobalBindings class.
        private final GlobalBindings bindings;
        private Idle(GlobalBindings bindings) {
            this.bindings = bindings;
        }

        public void defaultIdle() {
            robot.flywheel.setDefaultCommand(flywheel.commands.idleFlyWheel());
            robot.hood.setDefaultCommand(hood.commands.idleHood());
            robot.indexer.setDefaultCommand(indexer.commands.idleIndexer());
            robot.intake.setDefaultCommand(intake.commands.idleIntake());
            robot.kicker.setDefaultCommand(kicker.commands.idleKicker());
            robot.rack.setDefaultCommand(rack.commands.idleRack());
        }
    }

    /// Sim specific controls.
    public final class Simulation {
        /// The parent GlobalBindings class.
        private final GlobalBindings bindings;
        private Simulation(GlobalBindings bindings) {
            this.bindings = bindings;
        }

        /**
         * Resets the simulated field's game pieces.
         * @param button The {@link Trigger} to map to.
         */
        public void resetField(Trigger button) {
        }
    }

    /// Controls used to manipulate the game piece, not including advanced SOTM controls.
    public final class FuelControl {
        /// The parent GlobalBindings class.
        private final GlobalBindings bindings;
        private FuelControl(GlobalBindings bindings) {
            this.bindings = bindings;
        }

        /**
         * Intake only at the default speed.
         * @param button The {@link Trigger} to map to.
         */
        public void intake(Trigger button) {
            intake.setVelocity(IntakeSetpoint.INTAKE, button);
        }

        /**
         * Index into the flywheel using indexer and kicker.
         * @param button The {@link Trigger} to map to.
         */
        public void index(Trigger button) {
            indexer.setIndexer(IndexerSetpoint.INTAKE, button);
            kicker.setKicker(KickerSetpoint.INTAKE, button);
        }

        /**
         * Index into the flywheel while spinning the intake.
         * @param button The {@link Trigger} to map to.
         */
        public void indexWhileIntake(Trigger button) {
            intake(button);
            index(button);
        }

        /**
         * Ejects the fuel in the intake, not ejecting the indexed fuel.
         * @param button The {@link Trigger} to map to.
         */
        public void ejectIntake(Trigger button) {
            intake.setVelocity(IntakeSetpoint.EJECT, button);
        }

        /**
         * Ejects the fuel in the indexer/kicker, not ejecting the intake.
         * @param button The {@link Trigger} to map to.
         */
        public void ejectIndexer(Trigger button) {
            indexer.setIndexer(IndexerSetpoint.EJECT, button);
            kicker.setKicker(KickerSetpoint.EJECT, button);
        }

        /**
         * Ejects the fuel from everywhere.
         * @param button The {@link Trigger} to map to.
         */
        public void eject(Trigger button) {
            ejectIntake(button);
            ejectIndexer(button);
        }
    }

    public final class Scoring {
        /// The parent GlobalBindings class.
        private final GlobalBindings bindings;
        private Scoring(GlobalBindings bindings) {
            this.bindings = bindings;
        }

        /**
         * Spins up flywheel and sets hood to LOW setpoint before indexing into the flywheel.
         * @param button The {@link Trigger} to map to.
         */
        public void scoreLow(Trigger button) {
            flywheel.setVelocity(FlyWheelSetpoint.LOW, button);
            hood.setHood(HoodSetpoint.LOW, button);
            bindings.fuelControl.index(button.and(() -> robot.flywheel.isReady(FlyWheelSetpoint.LOW)));
        }
    }

    /// Controls for handling Drive controls.
    public final class Driving {
        /// The parent GlobalBindings class.
        private final GlobalBindings bindings;
        private Driving(GlobalBindings bindings) {
            this.bindings = bindings;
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
            controller.menu().onTrue(robot.drive.toggleCentricity());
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
         * @param button The button {@link Trigger} to map to.
         * @param normalTranslation translation speed scalar to go back to. [0, 1]
         * @param normalRotation rotation speed scalar to go back to. [0, 1]
         * @param newTranslation new translation speed scalar. [0, 1]
         * @param newRotation new rotation speed scalar. [0, 1]
         */
        public void changeSpeed(Trigger button, double normalTranslation, double normalRotation, double newTranslation, double newRotation) {
            button.whileTrue(robot.drive.scaleSpeed(newTranslation, newRotation))
                    .onFalse(robot.drive.scaleSpeed(normalTranslation, normalRotation));
        }
    }
}
