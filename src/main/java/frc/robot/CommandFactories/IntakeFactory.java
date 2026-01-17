package frc.robot.CommandFactories;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.RobotState;

public class IntakeFactory {
    public static Command runIntake0() {
        return Commands.parallel(RobotState.getIntakeArm().setIntakeArm0Position(Constants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS),
                RobotState.getIntake().runIntake0Voltage(Constants.Intake0ConstantsMilano.INTAKE_VOLTAGE));
    }

    public static Command runIntake1() {
        return Commands.parallel(RobotState.getIntakeArm().setIntakeArm1Position(Constants.IntakeArm1ConstantsMilano.INTAKE_DOWN_POS),
                RobotState.getIntake().runIntake1Voltage(Constants.Intake1ConstantsMilano.INTAKE_VOLTAGE));
    }

    public static Command setIntake0HomePos() {
        return Commands.parallel(RobotState.getIntakeArm().setIntakeArm1Position(Constants.IntakeArm0ConstantsMilano.INTAKE_HOME_POS),
                RobotState.getIntake().runIntake1Voltage(0));
    }

    public static Command setIntake1HomePos() {
        return Commands.parallel(RobotState.getIntakeArm().setIntakeArm1Position(Constants.IntakeArm1ConstantsMilano.INTAKE_HOME_POS),
                RobotState.getIntake().runIntake1Voltage(0));
    }
}
