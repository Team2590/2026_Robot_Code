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
    // Will need to change this when we have an intake arm
    if (RobotState.getIntake().getVoltage0() == 0 && !RobotState.getIntake().isDisabled0()) {
      RobotState.getIntake().getIO0().setVoltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE);
    } else {
      RobotState.getIntake().getIO0().stop();
    }

    // if (RobotState.getIntake().getVoltage1() == 0 &&
    // !RobotState.getIntake().isDisabled1()) {
    // RobotState.getIntake().getIO1().setVoltage(Constants.Intake1ConstantsMilano.INTAKE_VOLTAGE);
    // } else {
    // RobotState.getIntake().getIO1().stop();
    // }

  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getIntake().getIO0().stop();
    // RobotState.getIntake().getIO1().stop();
  }
}
