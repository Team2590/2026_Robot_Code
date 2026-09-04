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
  // @Getter
  // private static final CommandJoystick leftJoystick = new CommandJoystick(0);
  // @Getter
  // private static final CommandJoystick rightJoystick = new CommandJoystick(1);
  @Getter
  private static final CommandXboxController xboxController = new CommandXboxController(2);

  private static final Pose2d RESET_POSE = new Pose2d(12.911, 4.0838, new Rotation2d());

  public RobotContainer() {
    NemesisAutoBuilder.initialize();
    NemesisAutoBuilder.registerExampleAutos();
  }

  public static void configureBindings() {
    RobotState.getDrive().setDefaultCommand(DriveFactory.joystickDrive());

    xboxController.y().onTrue(
        Commands.runOnce(() -> {
          RobotState.getDrive().setPose(RESET_POSE);
          RobotState.getLocalization().setQuestPose(new Pose3d(RESET_POSE));
        })
    );

    xboxController.rightTrigger().whileTrue(new Shoot());
    xboxController.leftTrigger().onTrue(IntakeFactory.runIntake());
    xboxController.rightBumper().whileTrue(new ShootOverride());
    xboxController.leftBumper().whileTrue(new IntakeJiggle());
    xboxController.b().whileTrue(new SequentialCommandGroup(DriveCommands.atShootSetpointRight(), new Shoot()));
    xboxController.x().whileTrue(new SequentialCommandGroup(DriveCommands.atShootSetpointLeft(), new Shoot()));
    xboxController.a().whileTrue(new SequentialCommandGroup(DriveCommands.atShootSetpointLeft(), new Shoot()));
    xboxController.povLeft().onTrue(AllianceShiftUtil.weWonAuto());
    xboxController.povRight().onTrue(new SequentialCommandGroup(DriveCommands.atShootSetpointMiddle(), new Shoot()));

    // Top left paddle
    xboxController.povDown().onTrue(IntakeFactory.stopIntake());

    // Top right paddle
    xboxController.povUp().onTrue(IntakeFactory.runOuttake());
  }

  public Command getAutonomousCommand() {
    return NemesisAutoBuilder.getSelectedAuto();
  }
}
