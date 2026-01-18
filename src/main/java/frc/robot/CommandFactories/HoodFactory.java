package frc.robot.CommandFactories;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;

public class HoodFactory {
    public static Command setPosition(double position) {
        return RobotState.getHood().setPositionDegrees(position);
    }

    public static Command stop() {
        return RobotState.getHood().stop();
    }
}