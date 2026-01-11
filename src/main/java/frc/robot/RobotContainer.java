// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;

public class RobotContainer {
  private final CommandJoystick leftJoystick = new CommandJoystick(0);
  private final CommandJoystick rightJoystick = new CommandJoystick(1);

  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();
  }

  private void configureBindings() {
    leftJoystick.button(1).onTrue(Commands.run(() -> System.out.println("Hello, World!")));
    // Example: leftJoystick.button(2).onTrue(ScoringFactory.score());
  }

  public Command getAutonomousCommand() {
    return Commands.none();
    // // An example command will be run in autonomous
    // return Autos.exampleAuto(m_exampleSubsystem);
  }
}
