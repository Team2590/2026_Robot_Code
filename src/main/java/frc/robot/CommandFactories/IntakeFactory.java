package frc.robot.CommandFactories;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;

public class IntakeFactory {

    public static Command deployIntake() {
        return Commands.sequence(
                RobotState.getIntakeArm().deployIntakeArm(),
                Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArmAtTarget()));
    }

    public static Command deployIntakeWithFF() {
        return Commands.sequence(
                Commands.runOnce(() -> RobotState.getIntakeArm().setVoltage(10)),
                Commands.waitSeconds(0.5),
                RobotState.getIntakeArm().deployIntakeArm(),
                Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArmAtTarget()));
    }

    public static Command runIntake() {
        return Commands.sequence(
        Commands.runOnce(() -> CommandScheduler.getInstance().schedule(deployIntake())),
        RobotState.getIntake().runIntakeVoltage(SubsystemConstants.IntakeConstants.INTAKE_VOLTAGE));
    }

    public static Command runIntakeAuton() {
        return Commands.sequence(
        Commands.runOnce(() -> CommandScheduler.getInstance().schedule(deployIntakeWithFF())),
        RobotState.getIntake().runIntakeVoltage(SubsystemConstants.IntakeConstants.INTAKE_VOLTAGE));
    }

    public static Command setIntakeHomePos() {
        return Commands.parallel(RobotState.getIntakeArm().stowIntakeArm(),
                RobotState.getIntake().runIntakeVoltage(0));
    }

    public static Command stowIntake() {
  return Commands.sequence(
      RobotState.getIntakeArm().stowIntakeArm(),
      Commands.waitUntil(() -> RobotState.getIntakeArm().intakeArmAtTarget()),
      RobotState.getIntake().runIntakeVoltage(0));
}

    public static Command runOuttake() {
        return RobotState.getIntake().runIntakeVoltage(-SubsystemConstants.IntakeConstants.INTAKE_VOLTAGE);
    }

    public static Command stopIntake() {
        return RobotState.getIntake().runIntakeVoltage(0);
    }
// should with timeout be implemented?

}
