package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.SubsystemConstants;
import frc.robot.PhysicalConstants;
import frc.robot.RobotState;

public class HoodDefaultCommand extends Command {
  public HoodDefaultCommand() {
    addRequirements(RobotState.getHood());
  }

  @Override
  public void execute() {
    if (SubsystemConstants.tuningMode) {
      RobotState.getHood().getIO().setPositionDegreesTuning();
    } else {
      RobotState.getHood().setPositionDegrees(PhysicalConstants.HOOD_MIN + 0.1);
    }
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getHood().getIO().stop();
  }
}
