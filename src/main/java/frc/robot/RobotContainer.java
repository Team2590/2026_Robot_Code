// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.CommandFactories.DriveFactory;
import lombok.Getter;

public class RobotContainer {
  
  @Getter private static final CommandJoystick leftJoystick = new CommandJoystick(0);
  @Getter private static final CommandJoystick rightJoystick = new CommandJoystick(1);

  public RobotContainer() {
    // Configure the trigger bindings
  }

  public static void configureBindings() {
    //leftJoystick.button(1).onTrue(Commands.run(() -> System.out.println("Hello, World!")));
    RobotState.getDrive().setDefaultCommand(DriveFactory.joystickDrive());
    
    // Shooter controls (if shooter exists)
    if (RobotState.getShooter() != null) {
      // Right joystick trigger (button 1): Full auto shoot
      rightJoystick.button(1).whileTrue(RobotState.getShooter().shoot());
      
      // Right joystick button 2: Spin up flywheel (hold)
      rightJoystick.button(2).whileTrue(RobotState.getShooter().spinUpFull());
      
      // Right joystick button 3: Manual feed (hold)
      rightJoystick.button(3).whileTrue(RobotState.getShooter().feedManual());
      
      // Right joystick button 4: Reverse feeder (unjam)
      rightJoystick.button(4).whileTrue(RobotState.getShooter().reverseFeeder());
      
      // Right joystick button 5: Reset shot counter
      rightJoystick.button(5).onTrue(RobotState.getShooter().resetCounter());
    }
    
    // Example: leftJoystick.button(2).onTrue(ScoringFactory.score());
  }

  public Command getAutonomousCommand() {
    return Commands.none();
    // // An example command will be run in autonomous
    // return Autos.exampleAuto(m_exampleSubsystem);
  }
}
