package frc.robot.CommandFactories;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;

public class TurretFactory {
    public static Command setPosition(double position) {
        return RobotState.getTurret().setPosition(position);
    }

    public static Command stop() {
        return RobotState.getTurret().stop();
    }
}