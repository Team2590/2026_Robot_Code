package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;

public class SpindexerDefaultCommand extends Command {
  public SpindexerDefaultCommand() {
    addRequirements(RobotState.getSpindexer());
  }

  @Override
  public void execute() {
    RobotState.getSpindexer().getIO().stop();
  }
}
