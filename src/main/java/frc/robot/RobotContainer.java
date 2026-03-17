// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.Autos.NemesisAutoBuilder;
import frc.robot.CommandFactories.DriveFactory;
import frc.robot.CommandFactories.IntakeFactory;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.FeedForwardCharacterization;
import frc.robot.util.FuelVisualizer;
import lombok.Getter;

public class RobotContainer {
  @Getter
  private static final CommandJoystick leftJoystick = new CommandJoystick(0);
  @Getter
  private static final CommandJoystick rightJoystick = new CommandJoystick(1);
  @Getter
  private static final CommandXboxController xboxController = new CommandXboxController(2);

  private static final Pose2d RESET_POSE = new Pose2d(12.911, 4.0838, new Rotation2d());

  public RobotContainer() {
    NemesisAutoBuilder.initialize();
    NemesisAutoBuilder.registerExampleAutos();
  }

  public static void configureBindings() {
    RobotState.getDrive().setDefaultCommand(DriveFactory.joystickDrive());

    rightJoystick.button(5)
        .onTrue(
            Commands.runOnce(() -> {
              RobotState.getDrive().setPose(RESET_POSE);
              RobotState.getLocalization().setQuestPose(new Pose3d(RESET_POSE));
            })
                .ignoringDisable(true));
    rightJoystick.trigger().whileTrue(
      Commands.parallel(
      RobotState.getFeeder().runFeederVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE),
      RobotState.getSpindexer().runSpindexerVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE)
    ));
    leftJoystick.trigger().onTrue(IntakeFactory.runIntake0());
    leftJoystick.button(2).onTrue(IntakeFactory.runIntake1());
    // leftJoystick.povDown() dejam
    rightJoystick.povDown().whileTrue(RobotState.getHood().lowerHood());
    rightJoystick.button(4).onTrue(DriveCommands.atShootSetpointRight()).whileTrue(Commands.parallel(
      RobotState.getFeeder().runFeederVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE),
      RobotState.getSpindexer().runSpindexerVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE
    )));
    rightJoystick.button(3).onTrue(DriveCommands.atShootSetpointLeft()).whileTrue(Commands.parallel(
      RobotState.getFeeder().runFeederVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE),
      RobotState.getSpindexer().runSpindexerVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE
    )));
    rightJoystick.button(2).onTrue(DriveCommands.atShootSetpointMiddle()).whileTrue(Commands.parallel(
      RobotState.getFeeder().runFeederVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE),
      RobotState.getSpindexer().runSpindexerVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE
    )));
    leftJoystick.povDown().whileTrue(
        Commands.parallel(
            RobotState.getSpindexer()
                .runSpindexerVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_DEJAM_VOLTAGE),
            RobotState.getFeeder()
                .runFeederVoltage(SubsystemConstants.FeederConstants.FEEDER_DEJAM_VOLTAGE)));
    // we won auto rightJoystick.button(10);
    // we lost auto rightJoystick.button(idk);
  }

  public Command getAutonomousCommand() {
    return NemesisAutoBuilder.getSelectedAuto();
  }
}
