// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.auto.WorldModel;
import frc.robot.auto.pathgen.NemesisAutoBuilder;
import frc.robot.CommandFactories.DriveFactory;
import frc.robot.generated.TunerConstantsWrapper;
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

  private final WorldModel worldModel;
  private NemesisAutoBuilder autoBuilder;
  private final SendableChooser<Command> autoChooser = new SendableChooser<>();

  public RobotContainer() {
    worldModel = new WorldModel(
        () -> {
          var drive = RobotState.getDrive();
          return drive != null ? drive.getPose() : new Pose2d();
        },
        () -> {
          var fuelDet = RobotState.getFuelDetection();
          return fuelDet != null ? fuelDet.getFuelDetections() : new ArrayList<>();
        });

    initializeAuto();
  }

  private void initializeAuto() {
    var drive = RobotState.getDrive();
    if (drive == null) {
      autoChooser.setDefaultOption("No Auto", Commands.none());
      SmartDashboard.putData("Auto Chooser", autoChooser);
      return;
    }

    autoBuilder = new NemesisAutoBuilder(worldModel, drive::getPose);

    autoBuilder
        .setDepotLocation(Constants.FieldConstants.Blue.DEPOT_X, Constants.FieldConstants.Blue.DEPOT_Y)
        .setScoringLocation(Constants.FieldConstants.Blue.HUB_CENTER_X, Constants.FieldConstants.Blue.HUB_CENTER_Y)
        .setClimbLocation(Constants.FieldConstants.Blue.CLIMB_CENTER_X, Constants.FieldConstants.Blue.CLIMB_CENTER_Y);

    autoChooser.setDefaultOption("Dynamic Score + Climb", autoBuilder.dynamicScoreAndClimb());
    autoChooser.addOption("Full Field (Practice)", autoBuilder.fullFieldAuto());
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
