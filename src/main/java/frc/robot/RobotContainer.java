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
import frc.robot.subsystems.intake_arm.IntakeArm;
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
            Commands.runOnce(() -> {
              RobotState.getDrive().setPose(RESET_POSE);
              RobotState.getLocalization().setQuestPose(new Pose3d(RESET_POSE));
            })
                .ignoringDisable(true));
    rightJoystick.button(6).onTrue(Commands.runOnce(() -> RobotState.getLocalization().resetQuestPose()));
    rightJoystick.button(2).whileTrue(
    Commands.parallel(
    RobotState.getFeeder().runFeederVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE),
    RobotState.getSpindexer().runSpindexerVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE),
    Commands.sequence(
        RobotState.getIntakeArm().setIntakeArm0Position(IntakeArm.intakePush.get()),
        Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArm0AtTarget()),
        RobotState.getIntakeArm().setIntakeArm0Position(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS))));
     rightJoystick.button(1).onTrue(IntakeFactory.runIntake0());
    // rightJoystick.button(3).onTrue(IntakeFactory.runIntake0());
    leftJoystick.button(1).onTrue(IntakeFactory.runIntake1());
    // leftJoystick.button(2).whileTrue(
    // RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));

    leftJoystick.button(9).whileTrue(
        new FeedForwardCharacterization(
            RobotState.getFlywheel(),
            (volts) -> RobotState.getFlywheel().getIO().setVoltage(volts),
            () -> RobotState.getFlywheel().getRPM() * 1.5 / 60.0));

    xboxController.leftBumper().onTrue(
        Commands.runOnce(() -> RobotState.setUpdateQuest(true)));
    xboxController.rightBumper().onTrue(
        Commands.runOnce(() -> RobotState.setUpdateQuest(false)));
    xboxController.y().onTrue(DriveCommands.atShootSetpointRight());
    xboxController.x().onTrue(DriveCommands.atShootSetpointLeft());
  }

  public Command getAutonomousCommand() {
    return NemesisAutoBuilder.getSelectedAuto();
  }
}
