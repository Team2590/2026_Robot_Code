// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.CommandFactories.DriveFactory;
import frc.robot.commands.FeederCommands;
import frc.robot.commands.IntakeCommands;
import frc.robot.commands.SpindexerCommands;
import lombok.Getter;

public class RobotContainer {
  @Getter private static final CommandJoystick leftJoystick = new CommandJoystick(0);
  @Getter private static final CommandJoystick rightJoystick = new CommandJoystick(1);

  public RobotContainer() {
    // Configure the trigger bindings
  }

  public static void configureBindings() {
    RobotState.getDrive().setDefaultCommand(DriveFactory.joystickDrive());
    rightJoystick.button(5)
        .onTrue(
            Commands.runOnce(
                    () ->
                        RobotState.getDrive().setPose(
                            new Pose2d(RobotState.getDrive().getPose().getTranslation(), new Rotation2d())),
                    RobotState.getDrive())
                .ignoringDisable(true)
        );
    rightJoystick.button(6).onTrue(Commands.runOnce(() -> RobotState.getLocalization().resetQuestPose()));
    // Example: leftJoystick.button(2).onTrue(ScoringFactory.score());

    // Intake: Right trigger runs intake 0 at 6V continuously, releases cancels command (default stops it)
    rightJoystick.trigger()
        .onTrue(IntakeCommands.runIntake0Voltage(6.0).withName("Intake 0 Manual"));

    // Spindexer and Feeder: Left trigger runs both at specified voltages continuously, releases cancels commands (defaults stop them)
    leftJoystick.trigger()
        .onTrue(
            Commands.parallel(
                SpindexerCommands.runSpindexerVoltage(3.0).withName("Spindexer Manual"),
                FeederCommands.runFeederVoltage(6.0).withName("Feeder Manual")));
  }

  public Command getAutonomousCommand() {
    return Commands.none();
    // // An example command will be run in autonomous
    // return Autos.exampleAuto(m_exampleSubsystem);
  }
}