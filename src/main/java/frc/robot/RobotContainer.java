// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.auto.NemesisAutoBuilder;

import frc.robot.CommandFactories.DriveFactory;
import java.util.ArrayList;
import java.util.List;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.localization.Localization;
import frc.robot.subsystems.localization.LocalizationIOQuestNav;
import lombok.Getter;

public class RobotContainer {

  @Getter
  private static final CommandJoystick leftJoystick = new CommandJoystick(0);
  @Getter
  private static final CommandJoystick rightJoystick = new CommandJoystick(1);

  private NemesisAutoBuilder nemesisAutoBuilder;
  private final SendableChooser<Command> autoChooser = new SendableChooser<>();

  public RobotContainer() {
    initializeAuto();
  }

  private void initializeAuto() {
    var drive = RobotState.getDrive();
    if (drive == null) {
      autoChooser.setDefaultOption("No Auto", Commands.none());
      SmartDashboard.putData("Auto Chooser", autoChooser);
      return;
    }

    nemesisAutoBuilder = new NemesisAutoBuilder(
        () -> {
          var fuelDetection = RobotState.getFuelDetection();
          return fuelDetection != null ? fuelDetection.getFuelDetections() : new ArrayList<>();
        },
        drive::getPose);

    nemesisAutoBuilder
        .setDepotLocation(FieldConstants.Blue.DEPOT_X, FieldConstants.Blue.DEPOT_Y)
        .setScoringLocation(FieldConstants.Blue.HUB_CENTER_X, FieldConstants.Blue.HUB_CENTER_Y)
        .setClimbLocation(FieldConstants.Blue.CLIMB_CENTER_X, FieldConstants.Blue.CLIMB_CENTER_Y);

    autoChooser.setDefaultOption("Dynamic Score + Climb", nemesisAutoBuilder.dynamicScoreAndClimb());
    autoChooser.addOption("Do Nothing", Commands.none());

    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  public static void configureBindings() {
    leftJoystick.button(1).onTrue(Commands.run(() -> System.out.println("Hello, World!")));
    var drive = RobotState.getDrive();
    if (drive != null) {
      drive.setDefaultCommand(DriveFactory.joystickDrive());
    }
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
