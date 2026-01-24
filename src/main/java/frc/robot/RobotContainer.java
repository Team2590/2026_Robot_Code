// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.CommandFactories.DriveFactory;
import frc.robot.generated.TunerConstantsWrapper;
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
  private TunerConstantsWrapper constantsWrapper;
  private Intake intake;
  private Localization localization;
  private Drive drive;
  
  @Getter private static final CommandJoystick leftJoystick = new CommandJoystick(0);
  @Getter private static final CommandJoystick rightJoystick = new CommandJoystick(1);

  public RobotContainer() {
    // Configure the trigger bindings
  }

  public static void configureBindings() {
    leftJoystick.button(1).onTrue(Commands.run(() -> System.out.println("Hello, World!")));
    leftJoystick.button(2).onTrue(RobotState.getFlywheel().runFlywheelRPM(3000));
    leftJoystick.button(3).onTrue(RobotState.getFlywheel().runFlywheelRPM(0));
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
    // Example: leftJoystick.button(2).onTrue(ScoringFactory.score());
  }

  public Command getAutonomousCommand() {
    return Commands.none();
    // // An example command will be run in autonomous
    // return Autos.exampleAuto(m_exampleSubsystem);
  }
}