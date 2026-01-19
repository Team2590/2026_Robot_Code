package frc.robot.CommandFactories;

import frc.robot.RobotState;
import edu.wpi.first.wpilibj2.command.Command;

public class FlywheelFactory {
    public static Command runRpmTop(double rpm) {
        return RobotState.getFlywheel().runFlywheelTopRPM(rpm);
    }

    public static Command runRpmBottom(double rpm) {
        return RobotState.getFlywheel().runFlywheelBottom(rpm);
    }

    public static Command stopTop() {
        return RobotState.getFlywheel().runFlywheelTopRPM(0);
    }

    public static Command stopBottom() {
        return RobotState.getFlywheel().runFlywheelBottom(0);
    }
}
