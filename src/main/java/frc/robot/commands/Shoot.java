package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.PhysicalConstants;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotZone.Zones;
import frc.robot.util.AllianceShiftUtil;
import frc.robot.util.LoggedTunableNumber;

public class Shoot extends Command {
    public static LoggedTunableNumber maxVelocityScaler = new LoggedTunableNumber(
      "Drive/maxVelocityScaler", 1.0);

    public Shoot() {
        addRequirements(RobotState.getSpindexer(), RobotState.getFeeder(), RobotState.getHood());
    }

    @Override
    public void execute() {
        RobotState.getHood().setPositionDegrees(RobotState.getShootWhileMoveOutputs().hoodPositionDegrees);
        if (!RobotState.getTurret().atTarget() || !RobotState.getHood().atTarget()) {
            RobotState.getSpindexer().getIO().stop();
            RobotState.getFeeder().getIO().stop();
            Drive.setMaxVelocityScaler(1);
        } else if ((RobotZone.getZone().equals(Zones.ALLIANCE) && AllianceShiftUtil.getShiftInfo().hubActive()) || (RobotZone.getZone().equals(Zones.DEPOT) || RobotZone.getZone().equals(Zones.OUTPOST))) {
            RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
            RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE);
            Drive.setMaxVelocityScaler(maxVelocityScaler.get());
        } else {
            RobotState.getSpindexer().getIO().stop();
            RobotState.getFeeder().getIO().stop();
            Drive.setMaxVelocityScaler(1);
        }
    }

    @Override
    public void end(boolean interrupted) {
        RobotState.getSpindexer().getIO().stop();
        RobotState.getFeeder().getIO().stop();
        RobotState.getHood().setPositionDegrees(PhysicalConstants.HOOD_MIN + 0.1);
    }
}