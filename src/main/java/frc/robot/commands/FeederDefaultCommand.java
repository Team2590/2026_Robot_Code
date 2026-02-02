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
    if (RobotState.getFeeder().getVoltage() == 0 && !RobotState.getFeeder().isDisabled()) {
      RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE);
    } else {
      RobotState.getFeeder().getIO().stop();
    }
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getFeeder().getIO().stop();
  }
}
