// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.Autos.NemesisAutoBuilder;
import frc.robot.CommandFactories.DriveFactory;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.NemesisDriveToPoseStraight;
import frc.robot.commands.PrahasDriveToPose;
import lombok.Getter;

public class RobotContainer {
  @Getter
  private static final CommandJoystick leftJoystick = new CommandJoystick(0);
  @Getter
  private static final CommandJoystick rightJoystick = new CommandJoystick(1);

  public RobotContainer() {
    NemesisAutoBuilder.initialize();
    NemesisAutoBuilder.registerExampleAutos();
  }

  public static void configureBindings() {
    RobotState.getDrive().setDefaultCommand(DriveFactory.joystickDrive());
    rightJoystick.button(5)
        .onTrue(
            Commands.runOnce(
                () -> RobotState.getDrive().setPose(
                    new Pose2d(RobotState.getDrive().getPose().getTranslation(), new Rotation2d())),
                RobotState.getDrive())
                .ignoringDisable(true));
    rightJoystick.button(6).onTrue(Commands.runOnce(() -> RobotState.getLocalization().resetQuestPose()));
    rightJoystick.button(2).whileTrue(
        Commands.parallel(
            RobotState.getFeeder().runFeederVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE),
            RobotState.getSpindexer().runSpindexerVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE)));
    rightJoystick.button(1)
        .onTrue(
            new NemesisDriveToPoseStraight(
                RobotState.getDrive(), () -> new Pose2d(1.0, 0.0, new Rotation2d())));
    leftJoystick.button(2).whileTrue(
        RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
    leftJoystick.button(1)
        .onTrue(
            new PrahasDriveToPose(
                RobotState.getDrive(),
                () -> new Pose2d(2.0, 2.0, new Rotation2d(Math.PI / 2))));
  }

  public Command getAutonomousCommand() {
    return NemesisAutoBuilder.getSelectedAuto();
  }
}
