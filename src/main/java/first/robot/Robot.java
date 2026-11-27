// Copyright (c) 2025-2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Seconds;

import first.robot.mechanisms.*;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandNiDsXboxController;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.framework.RobotBase;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

// TODO
// Pathplanner when available
// Vision when available
// Entire Robot :)

public class Robot extends OpModeRobot {
  public final AgitatorMechanism agitator = new AgitatorMechanism();
  public final FlywheelMechanism flywheel = new FlywheelMechanism();
  public final HoodMechanism hood = new HoodMechanism();
  public final IndexerMechanism indexer = new IndexerMechanism();
  //public final IntakeMechanism intake = new IntakeMechanism();
  public final KickerMechanism kicker = new KickerMechanism();
  public final RackMechanism rack = new RackMechanism();
  //public final ShooterMechanism shooter = new ShooterMechanism();
  public final SwerveMechanism drive = new SwerveMechanism();

  /// WPILib Scheduler, handles all command scheduling.
  private final Scheduler scheduler = Scheduler.getDefault();

  public Robot() {
    DriverStationBackend.silenceJoystickConnectionAlert(true);
    // Make default telemetry path the root instead of /Telemetry.
    TelemetryRegistry.registerBackend("", TelemetryRegistry.getBackend(""));
    // Controls are determined by OpModes.
  }

  @Override
  public void robotPeriodic() {
    // Mechanism periodic updates run before the scheduler, matching the commands v2 Subsystem periodic order.
    agitator.periodic();
    flywheel.periodic();
    hood.periodic();
    indexer.periodic();
    kicker.periodic();
    rack.periodic();
    drive.periodic();
    // Simulation Periodic
    if (RobotBase.isSimulation()) {
      agitator.simulationPeriodic();
      flywheel.simulationPeriodic();
      hood.simulationPeriodic();
      indexer.simulationPeriodic();
      kicker.simulationPeriodic();
      rack.simulationPeriodic();
      drive.simulationPeriodic();
    }
    scheduler.run();
  }
}
