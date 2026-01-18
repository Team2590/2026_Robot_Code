package frc.robot.CommandFactories;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.Constants;

public class SpindexerFactory {
    public static Command runSpindexer() {
        return RobotState.getSpindexer().runSpindexerVoltage(Constants.SpindexerConstants.SPINDEXER_VOLTAGE);
    }
}
