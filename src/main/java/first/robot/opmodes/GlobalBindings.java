package first.robot.opmodes;

import first.robot.Robot;
import first.robot.mechanisms.*;
import first.robot.mechanisms.FlyWheelMechanism.Constants.ControlConstants.FlyWheelSetpoint;
import first.robot.mechanisms.HoodMechanism.Constants.ControlConstants.HoodSetpoint;
import first.robot.mechanisms.IndexerMechanism.Constants.ControlConstants.IndexerSetpoint;
import first.robot.mechanisms.IntakeMechanism.Constants.ControlConstants.IntakeSetpoint;
import first.robot.mechanisms.KickerMechanism.Constants.ControlConstants.KickerSetpoint;
import org.wpilib.command3.Trigger;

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
    public final SwerveMechanism.Bindings swerve;

    public final Idle idle;
    public final Simulation sim;
    public final FuelControl fuelControl;
    public final Scoring scoring;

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
        this.swerve = new SwerveMechanism.Bindings(robot);

        this.idle = new Idle(this);
        this.sim = new Simulation(this);
        this.fuelControl = new FuelControl(this);
        this.scoring = new Scoring(this);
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
}
