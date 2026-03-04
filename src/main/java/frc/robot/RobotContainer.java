// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import com.ctre.phoenix6.SignalLogger;
import frc.robot.Autos.NemesisAutoBuilder;
import frc.robot.CommandFactories.DriveFactory;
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

    // Existing bindings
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
    leftJoystick.button(2).whileTrue(
        RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));

    // SysId bindings
    //TODO: REMOVE AFTER TUNING
    leftJoystick.button(7).onTrue(Commands.runOnce(SignalLogger::start));
    leftJoystick.button(8).onTrue(Commands.runOnce(SignalLogger::stop));
    leftJoystick.button(9).whileTrue(RobotState.getFlywheel().sysIdQuasistaticForward());
    leftJoystick.button(10).whileTrue(RobotState.getFlywheel().sysIdQuasistaticReverse());
    leftJoystick.button(11).whileTrue(RobotState.getFlywheel().sysIdDynamicForward());
    leftJoystick.button(12).whileTrue(RobotState.getFlywheel().sysIdDynamicReverse());
  }

  public Command getAutonomousCommand() {
    return NemesisAutoBuilder.getSelectedAuto();
  }
}