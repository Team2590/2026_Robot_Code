package frc.robot.CommandFactories;

import frc.robot.RobotState;
import edu.wpi.first.wpilibj2.command.Command;

public class FlywheelFactory {
    public static Command runRpm(double rpm) {
        return RobotState.getFlywheel().runFlywheelRPM(rpm);
    }

    public static Command stop() {
        return RobotState.getFlywheel().runFlywheelRPM(0);
    }
}
