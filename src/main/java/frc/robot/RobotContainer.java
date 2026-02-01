// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.CommandFactories.DriveFactory;
import frc.robot.util.FuelVisualizer;
import lombok.Getter;

public class RobotContainer {
  @Getter private static final CommandJoystick leftJoystick = new CommandJoystick(0);
  @Getter private static final CommandJoystick rightJoystick = new CommandJoystick(1);

  public RobotContainer() {
    // Configure the trigger bindings
  }

  public static void configureBindings() {
    leftJoystick.button(1)
        .onTrue(Commands.runOnce(() -> CommandScheduler.getInstance().schedule(FuelVisualizer.shoot())));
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
    leftJoystick.button(2).onTrue(Commands.runOnce(() -> RobotState.getHood().setPositionDegrees(45)));
    leftJoystick.button(3).onTrue(Commands.runOnce(() -> RobotState.getFlywheel().runFlywheelRPM(10000)));
    leftJoystick.button(4).onTrue(Commands.runOnce(() -> FuelVisualizer.spawnStartingFuel()));
    // Example: leftJoystick.button(2).onTrue(ScoringFactory.score());
    rightJoystick.trigger().onTrue(Commands.runOnce(() -> RobotState.getIntake().runIntake0Voltage(6), RobotState.getIntake()))
      .onFalse(Commands.runOnce(() -> RobotState.getIntake().runIntake0Voltage(0), RobotState.getIntake()));
    leftJoystick.trigger().onTrue(Commands.runOnce(() -> RobotState.getSpindexer().runSpindexerVoltage(3), RobotState.getSpindexer()))
      .onFalse(Commands.runOnce(() -> RobotState.getSpindexer().runSpindexerVoltage(0), RobotState.getSpindexer()))
      .onTrue(Commands.runOnce(() -> RobotState.getFeeder().runFeederVoltage(6), RobotState.getFeeder()))
      .onFalse(Commands.runOnce(() -> RobotState.getFeeder().runFeederVoltage(0), RobotState.getFeeder()));
  }

  public Command getAutonomousCommand() {
    return Commands.none();
    // // An example command will be run in autonomous
    // return Autos.exampleAuto(m_exampleSubsystem);
  }
}