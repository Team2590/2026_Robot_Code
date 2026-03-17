package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotZone.Zones;
import frc.robot.util.AllianceShiftUtil;

public class Shoot extends Command {
    public Shoot() {
        addRequirements(RobotState.getSpindexer(), RobotState.getFeeder());
    }

    @Override
    public void execute() {
        if (!RobotState.getTurret().atTarget()) {
            RobotState.getSpindexer().getIO().stop();
            RobotState.getFeeder().getIO().stop();
        } else if ((RobotZone.getZone().equals(Zones.ALLIANCE) && AllianceShiftUtil.getShiftInfo().hubActive()) || (RobotZone.getZone().equals(Zones.DEPOT) || RobotZone.getZone().equals(Zones.OUTPOST))) {
            RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
            RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE);
        } else {
            RobotState.getSpindexer().getIO().stop();
            RobotState.getFeeder().getIO().stop();
        }
    }

    @Override
    public void end(boolean interrupted) {
        RobotState.getSpindexer().getIO().stop();
        RobotState.getFeeder().getIO().stop();
    }
}
