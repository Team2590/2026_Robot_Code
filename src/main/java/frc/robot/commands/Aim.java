package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.RobotState.ShootTarget;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotZone.Zones;
import frc.robot.util.ShootWhileMove.ShootWhileMoveOutputs;

public class Aim extends Command {

    public Aim() {
        RobotState robotState = RobotState.getInstance();
        addRequirements(robotState, RobotState.getTurret(), RobotState.getHood(), RobotState.getFlywheel());
    }

    @Override
    public void execute() {
        // Fix this when we get shooting while moving
        // ShootWhileMoveOutputs outputs = RobotState.getShootWhileMoveOutputs();
        // RobotState.getTurret().setPositionDegreesFieldRelative(outputs.turretPositionDegrees);
        // RobotState.getHood().setPositionDegrees(outputs.hoodPositionDegrees);
        // RobotState.getFlywheel().runFlywheelRPM(outputs.flywheelRPM);

        ChassisSpeeds chassisSpeeds = RobotState.getDrive().getChassisSpeeds();
        double chassisSpeedMps = Math.hypot(
            chassisSpeeds.vxMetersPerSecond,
            chassisSpeeds.vyMetersPerSecond);
        if (chassisSpeedMps > 0.7 * RobotState.getDrive().getMaxLinearSpeedMetersPerSec()) {
            RobotState.getHood().setPositionDegrees(16);
            return;
        }
        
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
