// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.Notifier;

import first.robot.mechanisms.SwerveDriveMechanism;

@Logged
public class Robot extends OpModeRobot {
  public Robot() {}

  public final SwerveDriveMechanism swerve = new SwerveDriveMechanism();

  private final Scheduler scheduler = Scheduler.getDefault();

  private final Notifier simulationNotifier = new Notifier(swerve::simIterate);

  @Override
  public void simulationInit()
  {
    simulationNotifier.startPeriodic(SwerveDriveMechanism.SIMULATION_PERIOD.in(Seconds));
  }

  @Override
  public void robotPeriodic() {
    swerve.periodic();
    scheduler.run();
    Epilogue.update(this);
  }
}
