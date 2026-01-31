package frc.robot.CommandFactories;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.RobotState;

public class IntakeFactory {
    public static Command runIntake0() {
        return Commands.parallel(RobotState.getIntakeArm().deployIntake0Arm(),
                RobotState.getIntake().runIntake0Voltage(Constants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
    }

    public static Command runIntake1() {
        return Commands.parallel(RobotState.getIntakeArm().deployIntake1Arm(),
                RobotState.getIntake().runIntake1Voltage(Constants.Intake1ConstantsMilano.INTAKE_VOLTAGE));
    }

    public static Command setIntake0HomePos() {
        return Commands.parallel(RobotState.getIntakeArm().stowIntake0Arm(),
                RobotState.getIntake().runIntake0Voltage(0));
    }

    public static Command setIntake1HomePos() {
        return Commands.parallel(RobotState.getIntakeArm().stowIntake1Arm(),
                RobotState.getIntake().runIntake1Voltage(0));
    }
}
