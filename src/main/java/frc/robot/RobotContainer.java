// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.CommandFactories.DriveFactory;
import frc.robot.generated.TunerConstantsWrapper;
import lombok.Getter;
import frc.robot.Constants;

public class RobotContainer {
  
  @Getter private static final CommandJoystick leftJoystick = new CommandJoystick(Constants.ElectricalConstants.LEFT_JOYSTICK_ID);
  @Getter private static final CommandJoystick rightJoystick = new CommandJoystick(Constants.ElectricalConstants.RIGHT_JOYSTICK_ID);

  public RobotContainer() {
    // Configure the trigger bindings
  }

  public static void configureBindings() {
    leftJoystick.button(Constants.ElectricalConstants.BUTTON_1).onTrue(Commands.run(() -> System.out.println("Hello, World!")));
    leftJoystick.button(Constants.ElectricalConstants.BUTTON_2).onTrue(RobotState.getFlywheel().runFlywheelRPM(Constants.ControlConstants.FLYWHEEL_TEST_RPM));
    leftJoystick.button(Constants.ElectricalConstants.BUTTON_3).onTrue(RobotState.getFlywheel().runFlywheelRPM(Constants.ControlConstants.FLYWHEEL_STOP_RPM));
    RobotState.getDrive().setDefaultCommand(DriveFactory.joystickDrive());
    // Example: leftJoystick.button(2).onTrue(ScoringFactory.score());
  }

  public Command getAutonomousCommand() {
    return Commands.none();
    // // An example command will be run in autonomous
    // return Autos.exampleAuto(m_exampleSubsystem);
  }
}