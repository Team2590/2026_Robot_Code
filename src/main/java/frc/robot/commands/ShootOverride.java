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

public class ShootOverride extends Command {
    public static LoggedTunableNumber maxVelocityScaler = new LoggedTunableNumber(
      "Drive/maxVelocityScaler", 0.25);

    public ShootOverride() {
        addRequirements(RobotState.getSpindexer(), RobotState.getFeeder(), RobotState.getHood());
    }

    @Override
    public void execute() {
        if (RobotState.getHood().isInTrenchZone()) {
            RobotState.getSpindexer().getIO().stop();
            RobotState.getFeeder().getIO().stop();
            RobotState.getHood().setPositionDegrees(PhysicalConstants.HOOD_MIN + 0.1);
            if (RobotState.getHood().getPositionDegrees() <= PhysicalConstants.HOOD_MIN + 1.0) {
                Drive.setMaxVelocityScaler(1);
            }
            return;
        }
        Drive.setMaxVelocityScaler(maxVelocityScaler.get());
        RobotState.getHood().setPositionDegrees(RobotState.getShootWhileMoveOutputs().hoodPositionDegrees);
        RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
        RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE);
    }

    @Override
    public void end(boolean interrupted) {
        RobotState.getSpindexer().getIO().stop();
        RobotState.getFeeder().getIO().stop();
        RobotState.getHood().setPositionDegrees(PhysicalConstants.HOOD_MIN + 0.1);
        Drive.setMaxVelocityScaler(1);
    }
}
