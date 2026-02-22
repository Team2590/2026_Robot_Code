package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.util.ShootWhileMove;
import frc.robot.util.ShootWhileMove.ShootWhileMoveOutputs;

public class Aim extends Command {

    public Aim() {
        addRequirements(RobotState.getTurret(), RobotState.getHood(), RobotState.getFlywheel());
    }

    @Override
    public void execute() {
        ShootWhileMoveOutputs outputs = RobotState.getShootWhileMoveOutputs();
        RobotState.getTurret().setPositionDegreesFieldRelative(outputs.turretPositionDegrees);
        RobotState.getHood().setPositionDegrees(outputs.hoodPositionDegrees);
        RobotState.getFlywheel().runFlywheelRPM(outputs.flywheelRPM);
    }
    // REFACTOR LATER: Not good that it's a variable in RobotState
}
