package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;

public class FlywheelDefaultCommand extends Command {
  public FlywheelDefaultCommand() {
    addRequirements(RobotState.getFlywheel());
  }

  @Override
  public void execute() {
    if (SubsystemConstants.tuningMode) {
      RobotState.getFlywheel().getIO().setRPMTuning();
    } else {
      RobotState.getFlywheel().runFlywheelRPM(
          RobotState.getShootWhileMoveOutputs().flywheelRPM);
    }
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getFlywheel().getIO().stop();
  }
}
