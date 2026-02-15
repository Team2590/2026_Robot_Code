package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;

public class FeederDefaultCommand extends Command {
  public FeederDefaultCommand() {
    addRequirements(RobotState.getFeeder());
  }

  @Override
  public void execute() {
    RobotState.getFeeder().getIO().stop();
  }
}
