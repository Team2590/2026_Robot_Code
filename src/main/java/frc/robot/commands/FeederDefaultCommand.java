package frc.robot.commands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.util.AllianceShiftUtil;
import frc.robot.util.AllianceShiftUtil.ShiftPhase;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotZone.Zones;


public class FeederDefaultCommand extends Command {
  public FeederDefaultCommand() {
    addRequirements(RobotState.getFeeder());
  }

  @Override
  public void execute() {
    if (!SubsystemConstants.tuningMode && !DriverStation.isAutonomous()) {
      if (!RobotState.getTurret().atTarget() || !RobotState.getHood().atTarget()) {
        RobotState.getFeeder().getIO().stop();
      }

      if (AllianceShiftUtil.getShiftInfo().hubActive() && RobotZone.getZone().equals(Zones.ALLIANCE)) {
        RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
      } else if (!AllianceShiftUtil.getShiftInfo().currentPhase().equals(ShiftPhase.ENDGAME)
          && (RobotZone.getZone().equals(Zones.DEPOT) || RobotZone.getZone().equals(Zones.OUTPOST) && AllianceShiftUtil.getShiftInfo().remainingTime() > 16)) {
        RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE); 
      } else {
        RobotState.getFeeder().getIO().stop();
      }
    } else if (DriverStation.isAutonomous() && RobotZone.getZone().equals(Zones.ALLIANCE)) {
        RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
    }
  }
}
