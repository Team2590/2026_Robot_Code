package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.PhysicalConstants;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake_arm.IntakeArmIO;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotZone.Zones;
import frc.robot.util.AllianceShiftUtil;
import frc.robot.util.LoggedTunableNumber;

public class Shoot extends Command {
    public static LoggedTunableNumber maxVelocityScaler = new LoggedTunableNumber(
      "Drive/maxVelocityScaler", 0.4);
    private double resetTime = 0.0;
    private boolean retractedForTrench = false;

    public Shoot() {
        addRequirements(RobotState.getSpindexer(), RobotState.getFeeder(), RobotState.getHood());
        resetTime = 0.0;
    }

    @Override
    public void execute() {
        if (RobotState.getHood().isInTrenchZone()) {
            RobotState.getSpindexer().getIO().stop();
            RobotState.getFeeder().getIO().stop();
            RobotState.getHood().setPositionDegrees(PhysicalConstants.HOOD_MIN + 0.1);
            if (RobotState.getHood().getPositionDegrees() <= PhysicalConstants.HOOD_MIN + 1.0) {
                Drive.setMaxVelocityScaler(1);
                Drive.setLimitAcceleration(false);
            }
            resetTime = 0.0;
            retractedForTrench = true;
            return;
        }
        if (RobotZone.getZone() == RobotZone.Zones.ALLIANCE){
            Drive.setLimitAcceleration(true);
            Drive.setMaxVelocityScaler(maxVelocityScaler.get());
        }
        RobotState.getHood().setPositionDegrees(RobotState.getShootWhileMoveOutputs().hoodPositionDegrees);
        if (retractedForTrench) {
            retractedForTrench = false;
            return;
        }
        if (DriverStation.isAutonomous() && RobotState.getHood().atTarget() && RobotZone.getZone() == RobotZone.Zones.ALLIANCE) {
            RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
            RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE);
        } else if (Timer.getTimestamp() < resetTime && !RobotState.getTurret().isFarFromTarget()) {
            RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
            RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE);
            if(RobotState.getTurret().atTarget() && RobotState.getHood().atTarget()){
                resetTime = Timer.getTimestamp() + 0.3;
            }
        } else if (!RobotState.getTurret().atTarget() || !RobotState.getHood().atTarget()) {
            RobotState.getSpindexer().getIO().stop();
            RobotState.getFeeder().getIO().stop();
        } else if (RobotZone.getZone() == RobotZone.Zones.OUTPOST || RobotZone.getZone() == RobotZone.Zones.DEPOT) {
            RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
            RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE);
        } else if (RobotZone.getZone().equals(Zones.ALLIANCE) && AllianceShiftUtil.getShiftInfo().hubActive()) {
            RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
            RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE);
            resetTime = Timer.getTimestamp() + 0.3;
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
        Drive.setMaxVelocityScaler(1);
        Drive.setLimitAcceleration(false);
    }
}
