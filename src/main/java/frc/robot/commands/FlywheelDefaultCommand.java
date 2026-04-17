package frc.robot.commands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;

public class FlywheelDefaultCommand extends Command {
  private double resetTime = 0;

  @Override
    public void initialize() {
        resetTime = Timer.getTimestamp() + 2;
    }

  public FlywheelDefaultCommand() {
    addRequirements(RobotState.getFlywheel());
  }

  @Override
  public void execute() {
    if (SubsystemConstants.tuningMode) {
      RobotState.getFlywheel().getIO().setRPMTuning();
    } else {
      if (DriverStation.isAutonomous() && Timer.getTimestamp() < resetTime) {
        RobotState.getFlywheel().getIO().setVoltage(0);
      } else {
        RobotState.getFlywheel().runFlywheelRPM(
            RobotState.getShootWhileMoveOutputs().flywheelRPM);
      }
    }
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getFlywheel().getIO().stop();
  }
}
