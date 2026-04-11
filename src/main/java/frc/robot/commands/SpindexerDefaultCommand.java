package frc.robot.commands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.util.AllianceShiftUtil;
import frc.robot.util.AllianceShiftUtil.ShiftPhase;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotZone.Zones;
import frc.robot.subsystems.drive.Drive;

public class SpindexerDefaultCommand extends Command {
  public SpindexerDefaultCommand() {
    addRequirements(RobotState.getSpindexer());
  }

  @Override
  public void execute() {
    if (!SubsystemConstants.tuningMode && !DriverStation.isAutonomous()) {
      if (!RobotState.getTurret().atTarget() || !RobotState.getHood().atTarget()) {
        RobotState.getSpindexer().getIO().stop();
        Drive.setLimitAcceleration(false);
        Drive.setMaxVelocityScaler(1);
      }

      if (RobotZone.getZone() == RobotZone.Zones.ALLIANCE){
          Drive.setLimitAcceleration(true);
          Drive.setMaxVelocityScaler(Shoot.maxVelocityScaler.get());
      } else {
          Drive.setLimitAcceleration(false);
          Drive.setMaxVelocityScaler(1);
      }

      if (AllianceShiftUtil.getShiftInfo().hubActive() && RobotZone.getZone().equals(Zones.ALLIANCE)) {
        RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
      } else if (!AllianceShiftUtil.getShiftInfo().currentPhase().equals(ShiftPhase.ENDGAME)
          && (RobotZone.getZone().equals(Zones.DEPOT) || RobotZone.getZone().equals(Zones.OUTPOST) && AllianceShiftUtil.getShiftInfo().remainingTime() > 16)) {
        RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE); 
      } else {
        RobotState.getSpindexer().getIO().stop();
      }
    } else if (DriverStation.isAutonomous() && RobotZone.getZone().equals(Zones.ALLIANCE)) {
        RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
    }
  }
}
