package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;

public class IntakeDefaultCommand extends Command {
  public IntakeDefaultCommand() {
    addRequirements(RobotState.getIntake());
  }

  @Override
  public void execute() {
    RobotState.getIntake().getIO0().setVoltage(0);
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getIntake().getIO0().stop();
  }
}
