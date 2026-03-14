package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;

public class TurretDefaultCommand extends Command {
  public TurretDefaultCommand() {
    addRequirements(RobotState.getTurret());
  }

  @Override
  public void execute() {
    if (SubsystemConstants.tuningMode) {
      // RobotState.getTurret().setPositionDegreesFieldRelative(0);
      RobotState.getTurret().getIO().setPositionDegreesTuning();
    } else {
      RobotState.getTurret().setPositionDegreesFieldRelative(
          RobotState.getShootWhileMoveOutputs().turretPositionDegrees);
    }
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getTurret().getIO().stop();
  }
}
