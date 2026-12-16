// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import dev.doglog.DogLog;
import dev.doglog.DogLogOptions;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Wrist;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.utils.RobotVisualizer;

public class Robot extends TimedRobot {
  private Command m_autonomousCommand;
  private CommandXboxController controller = new CommandXboxController(0);
  private RobotVisualizer visualizer = new RobotVisualizer();
  private Telemetry telemetry;
  private Swerve swerve;
  private Elevator elevator;
  private Arm arm;
  private Wrist wrist;
  private Climber climber;

  private final RobotContainer m_robotContainer;

  public Robot() {
    m_robotContainer = new RobotContainer();
    swerve = new Swerve();
    elevator = new Elevator(visualizer);
    arm = new Arm(visualizer);
    wrist = new Wrist(visualizer);
    climber = new Climber(visualizer);

    telemetry = new Telemetry(TunerConstants.kSpeedAt12Volts.magnitude());

    swerve.registerTelemetry(telemetry::telemeterize);
    configureBindings();
  }

  public void configureBindings(){
    swerve.setDefaultCommand(swerve.defaultDriving(
                controller::getLeftY,
                controller::getLeftX,
                controller::getRightX));

    DogLog.setOptions(new DogLogOptions().withNtPublish(true));
    controller.a().whileTrue(elevator.setElevatorPosition(0));
    controller.b().whileTrue(elevator.setElevatorPosition(0.6731));
    controller.x().whileTrue(Commands.parallel(arm.setArmAngle(Units.degreesToRadians(112)), wrist.setWristAngle(90)));
    controller.y().whileTrue(Commands.parallel(arm.setArmAngle(0), wrist.setWristAngle(0)));
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {}

  @Override
  public void teleopInit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}
}
