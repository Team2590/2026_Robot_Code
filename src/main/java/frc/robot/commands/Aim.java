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
        ShootWhileMoveOutputs outputs = ShootWhileMove.updateOutputs();
        if (outputs.isPossible) {
            RobotState.getFlywheel().runFlywheelRPM(outputs.motorRPM);
        }
    }
}
