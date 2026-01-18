package frc.robot.CommandFactories;

import frc.robot.RobotState;
import edu.wpi.first.wpilibj2.command.Command;

public class FlywheelFactory {
    public static Command runRpmTopspin(double rpm) {
        return RobotState.getFlywheel().runFlywheelTopspinRPM(rpm);
    }

    public static Command runRpmBackspin(double rpm) {
        return RobotState.getFlywheel().runFlywheelBackspinRPM(rpm);
    }

    public static Command stopTopspin() {
        return RobotState.getFlywheel().runFlywheelTopspinRPM(0);
    }

    public static Command stopBackspin() {
        return RobotState.getFlywheel().runFlywheelBackspinRPM(0);
    }
}
