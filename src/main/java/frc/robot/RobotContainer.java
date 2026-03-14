// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.RobotState;
import frc.robot.subsystems.localization.LocalizationConstants;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.Autos.NemesisAutoBuilder;
import frc.robot.CommandFactories.DriveFactory;
import frc.robot.CommandFactories.IntakeFactory;
import frc.robot.commands.FeedForwardCharacterization;
import frc.robot.util.FuelVisualizer;
import lombok.Getter;

public class RobotContainer {
  @Getter
  private static final CommandJoystick leftJoystick = new CommandJoystick(0);
  @Getter
  private static final CommandJoystick rightJoystick = new CommandJoystick(1);

  private static final Pose3d POSE_RESET_POSITION =
      new Pose3d(10.0, 10.0, 0.0, new Rotation3d(0, 0, 0));

  public RobotContainer() {
    NemesisAutoBuilder.initialize();
    NemesisAutoBuilder.registerExampleAutos();
  }

  public static void configureBindings() {
    leftJoystick.button(1)
        .onTrue(Commands.runOnce(() -> CommandScheduler.getInstance().schedule(FuelVisualizer.shoot())));
    leftJoystick.button(2).onTrue(Commands.runOnce(() -> {
      RobotState.getFlywheel().runFlywheelRPM(1000);
      RobotState.getHood().setPositionDegrees(30);
    }));
    RobotState.getDrive().setDefaultCommand(DriveFactory.joystickDrive());

    // Existing bindings
    rightJoystick.button(5)
        .onTrue(
            Commands.runOnce(
                () -> RobotState.getDrive().setPose(
                    new Pose2d(RobotState.getDrive().getPose().getTranslation(), new Rotation2d())),
                RobotState.getDrive())
                .ignoringDisable(true));
    rightJoystick.button(6).onTrue(Commands.runOnce(() -> RobotState.getLocalization().resetQuestPose()));
    rightJoystick
        .button(7)
        .onTrue(
            Commands.runOnce(
                () -> {
                  RobotState.getDrive().setPose(POSE_RESET_POSITION.toPose2d());
                  RobotState
                      .getLocalization()
                      .setQuestPose(POSE_RESET_POSITION.plus(LocalizationConstants.robotToQuest));
                },
                RobotState.getDrive())
                .ignoringDisable(true));
    // rightJoystick.button(2).whileTrue(
    // Commands.parallel(
    // RobotState.getFeeder().runFeederVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE),
    // RobotState.getSpindexer().runSpindexerVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE)));
    rightJoystick.button(2).onTrue(IntakeFactory.runIntake0());
    // rightJoystick.button(3).onTrue(IntakeFactory.runIntake0());
    leftJoystick.button(1).onTrue(IntakeFactory.runIntake1());
    // leftJoystick.button(2).whileTrue(
    // RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));

    leftJoystick.button(9).whileTrue(
        new FeedForwardCharacterization(
            RobotState.getFlywheel(),
            (amps) -> RobotState.getFlywheel().getIO().setCurrent(amps),
            () -> RobotState.getFlywheel().getRPM() * 1.5 / 60.0));
  }

  public Command getAutonomousCommand() {
    return NemesisAutoBuilder.getSelectedAuto();
  }
}
