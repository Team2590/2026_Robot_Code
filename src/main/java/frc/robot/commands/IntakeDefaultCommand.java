package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.RobotState;

public class IntakeDefaultCommand extends Command {
  public IntakeDefaultCommand() {
    addRequirements(RobotState.getIntake());
  }

  @Override
  public void execute() {
    if (RobotState.getIntake().getVoltage0() == 0) { // Will need to change this when we have an intake arm
      RobotState.getIntake().getIO0().setVoltage(Constants.Intake0ConstantsMilano.INTAKE_VOLTAGE);
    }

    // if (RobotState.getIntake().getVoltage1() == 0) {
    // RobotState.getIntake().getIO1().setVoltage(Constants.Intake1ConstantsMilano.INTAKE_VOLTAGE);
    // }
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getIntake().getIO0().stop();
    // RobotState.getIntake().getIO1().stop();
  }
}
