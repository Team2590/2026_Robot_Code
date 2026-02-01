package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.RobotState;

public class FlywheelDefaultCommand extends Command {
  public FlywheelDefaultCommand() {
    addRequirements(RobotState.getFlywheel());
  }

  @Override
  public void execute() {
    RobotState.getFlywheel().getIO().setRPM();
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getFlywheel().getIO().stop();
  }
}
