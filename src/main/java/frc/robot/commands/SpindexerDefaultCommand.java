package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.RobotState;

public class SpindexerDefaultCommand extends Command {
  public SpindexerDefaultCommand() {
    addRequirements(RobotState.getSpindexer());
  }

  @Override
  public void execute() {
    if (RobotState.getSpindexer().getVoltage() == 0) {
      RobotState.getSpindexer().getIO().setVoltage(Constants.SpindexerConstants.SPINDEXER_VOLTAGE);
    }
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getSpindexer().getIO().stop();
  }
}
