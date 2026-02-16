package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.util.ShootWhileMove.ShootWhileMoveOutputs;

public class Aim extends Command {
    ShootWhileMoveOutputs outputs;

    public Aim(ShootWhileMoveOutputs outputs) {
        this.outputs = outputs;
    }

    @Override
    public void execute() {
        RobotState.getTurret().setPositionDegreesFieldRelative(outputs.turretPositionDegrees);
        RobotState.getHood().setPositionDegrees(outputs.hoodPositionDegrees);
        RobotState.getFlywheel().runFlywheelRPM(outputs.flywheelRPM);
    }
}
