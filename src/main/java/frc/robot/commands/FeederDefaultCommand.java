package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;

public class FeederDefaultCommand extends Command {
  public FeederDefaultCommand() {
    addRequirements(RobotState.getFeeder());
  }

  @Override
  public void execute() {
    if (RobotState.getFeeder().getVelocityRPM() == 0 && !RobotState.getFeeder().isDisabled()) {
      RobotState.getFeeder().getIO().setRPM(SubsystemConstants.FeederConstants.FEEDER_RPM);
    } else {
      RobotState.getFeeder().getIO().stop();
    }
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getFeeder().getIO().stop();
  }
}
