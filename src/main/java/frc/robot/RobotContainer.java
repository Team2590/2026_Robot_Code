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
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.Autos.NemesisAutoBuilder;
import frc.robot.CommandFactories.DriveFactory;
import frc.robot.CommandFactories.IntakeFactory;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.FeedForwardCharacterization;
import frc.robot.commands.IntakeJiggle;
import frc.robot.util.AllianceShiftUtil;
import frc.robot.commands.Shoot;
import frc.robot.commands.ShootOverride;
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
    rightJoystick.trigger().whileTrue(new Shoot());
    leftJoystick.trigger().onTrue(IntakeFactory.runIntake0());
    leftJoystick.button(2).onTrue(IntakeFactory.runIntake1());
    leftJoystick.povUp().whileTrue(new ShootOverride());
    leftJoystick.povDown().whileTrue(
        RobotState.getFeeder()
                .runFeederVoltage(SubsystemConstants.FeederConstants.FEEDER_DEJAM_VOLTAGE));
    rightJoystick.povUp().whileTrue(new IntakeJiggle());
    rightJoystick.povDown().whileTrue(RobotState.getHood().lowerHood());
    rightJoystick.button(4).whileTrue(new SequentialCommandGroup(DriveCommands.atShootSetpointRight(), new Shoot()));
    rightJoystick.button(3).whileTrue(new SequentialCommandGroup(DriveCommands.atShootSetpointLeft(), new Shoot()));
    rightJoystick.button(2).whileTrue(new SequentialCommandGroup(DriveCommands.atShootSetpointMiddle(), new Shoot()));
    leftJoystick.button(4).whileTrue(new SequentialCommandGroup(DriveCommands.atShootSetpointRightRotated180(), new Shoot()));
    leftJoystick.button(3).whileTrue(new SequentialCommandGroup(DriveCommands.atShootSetpointLeftRotated180(), new Shoot()));
    rightJoystick.button(11).onTrue(AllianceShiftUtil.weWonAuto());
    rightJoystick.button(15).onTrue(AllianceShiftUtil.weLostAuto());
  }

  public Command getAutonomousCommand() {
    return NemesisAutoBuilder.getSelectedAuto();
  }
}
