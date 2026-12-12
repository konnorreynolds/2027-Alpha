// Copyright (c) 2025-2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.mechanisms.*;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.framework.RobotBase;
import org.wpilib.telemetry.TelemetryRegistry;

// TODO
// Pathplanner when available
// Vision when available
// Entire Robot :)

public class Robot extends OpModeRobot {
  /// Initialize all of our subsystems
  public final FlyWheelMechanism flywheel = new FlyWheelMechanism();
  public final HoodMechanism hood = new HoodMechanism();
  public final IndexerMechanism indexer = new IndexerMechanism();
  public final IntakeMechanism intake = new IntakeMechanism();
  public final KickerMechanism kicker = new KickerMechanism();
  public final RackMechanism rack = new RackMechanism();
  public final SwerveMechanism swerve = new SwerveMechanism();

  /// WPILib Scheduler, handles all command scheduling.
  private final Scheduler scheduler = Scheduler.getDefault();

  public Robot() {
    // Disable controller not connected warnings.
    DriverStationBackend.silenceJoystickConnectionAlert(true);
    // Make default telemetry path the root instead of /Telemetry.
    TelemetryRegistry.registerBackend("", TelemetryRegistry.getBackend(""));
    // Controls are determined by selected OpMode on the driverstation.
  }

  @Override
  public void robotPeriodic() {
    // Mechanism periodic updates run before the scheduler, matching the commands v2 Subsystem periodic order.
    flywheel.periodic();
    hood.periodic();
    indexer.periodic();
    intake.periodic();
    kicker.periodic();
    rack.periodic();
    swerve.periodic();
    // Simulation Periodic
    if (RobotBase.isSimulation()) {
      flywheel.simulationPeriodic();
      hood.simulationPeriodic();
      indexer.simulationPeriodic();
      intake.simulationPeriodic();
      kicker.simulationPeriodic();
      rack.simulationPeriodic();
      swerve.simulationPeriodic();
    }
    scheduler.run();
  }
}
