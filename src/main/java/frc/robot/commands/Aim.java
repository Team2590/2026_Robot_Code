package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.util.ShootWhileMove;
import frc.robot.RobotState.ShootTarget;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotZone.Zones;
import frc.robot.util.ShootWhileMove.ShootWhileMoveOutputs;

public class Aim extends Command {

    public Aim() {
        addRequirements(RobotState.getTurret(), RobotState.getHood(), RobotState.getFlywheel());
    }

    @Override
    public void execute() {
        // Fix this when we get shooting while moving
        // ShootWhileMoveOutputs outputs = RobotState.getShootWhileMoveOutputs();
        // RobotState.getTurret().setPositionDegreesFieldRelative(outputs.turretPositionDegrees);
        // RobotState.getHood().setPositionDegrees(outputs.hoodPositionDegrees);
        // RobotState.getFlywheel().runFlywheelRPM(outputs.flywheelRPM);
        
        Zones zone = RobotZone.getZone();

        if (zone == Zones.ALLIANCE) {
          RobotState.setShootTarget(ShootTarget.SCORING_HUB);
        } else if (zone == Zones.OUTPOST) {
          RobotState.setShootTarget(ShootTarget.PASSING_OUTPOST); 
        } else if (zone == Zones.DEPOT) {
          RobotState.setShootTarget(ShootTarget.PASSING_DEPOT); 
        } else {
          RobotState.setShootTarget(ShootTarget.NONE);
        }
    }
}
