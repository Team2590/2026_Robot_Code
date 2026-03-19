package frc.robot.CommandFactories;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;

public class IntakeFactory {
    public static Command runIntake0() {
     return Commands.sequence(
       Commands.runOnce(() -> CommandScheduler.getInstance().schedule(deployIntake0AndStow1())),
       RobotState.getIntake().runIntake0Voltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
}


    public static Command runIntake1() {
    return Commands.sequence(
      Commands.runOnce(() -> CommandScheduler.getInstance().schedule(deployIntake1AndStow0())),
      RobotState.getIntake().runIntake1Voltage(SubsystemConstants.Intake1ConstantsMilano.INTAKE_VOLTAGE));
}


    public static Command setIntake0HomePos() {
        return Commands.parallel(RobotState.getIntakeArm().stowIntake0Arm(),
                RobotState.getIntake().runIntake0Voltage(0));
    }

    public static Command setIntake1HomePos() {
        return Commands.parallel(RobotState.getIntakeArm().stowIntake1Arm(),
                RobotState.getIntake().runIntake1Voltage(0));
    }

    public static Command deployIntake0AndStow1() {
  return Commands.sequence(
      RobotState.getIntakeArm().stowIntake1Arm(),
      Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArm1AtTarget()),
      Commands.runOnce(() -> RobotState.getIntake().getIO1().setVoltage(SubsystemConstants.Intake0ConstantsMilano.INTAKE_VOLTAGE)),
      RobotState.getIntakeArm().deployIntake0Arm(),
      Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArm0AtTarget()));
}


public static Command deployIntake1AndStow0() {
  return Commands.sequence(
      RobotState.getIntakeArm().stowIntake0Arm(),
      Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArm0AtTarget()),
      Commands.runOnce(() -> RobotState.getIntake().getIO0().setVoltage(0)),
      RobotState.getIntakeArm().deployIntake1Arm(),
      Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArm1AtTarget()));
}
// should with timeout be implemented?

}
