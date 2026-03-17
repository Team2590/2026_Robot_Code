package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.subsystems.intake_arm.IntakeArm;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotZone.Zones;
import frc.robot.util.AllianceShiftUtil;
import frc.robot.util.LoggedTunableNumber;

public class Shoot extends Command {
    private boolean movingToPush = true;
    public static LoggedTunableNumber maxVelocityScaler = new LoggedTunableNumber(
      "Drive/maxVelocityScaler", 1.0);

    public Shoot() {
        addRequirements(RobotState.getSpindexer(), RobotState.getFeeder());
    }

    @Override
    public void initialize() {
        movingToPush = true;
        RobotState.getIntakeArm().intakeArmIO0.setPosition(IntakeArm.intakePush.get());
    }

    @Override
    public void execute() {
        if (!RobotState.getTurret().atTarget()) {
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

        // Intake arm cycling
        ChassisSpeeds speeds = RobotState.getDrive().getChassisSpeeds();
        boolean isStationary = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) < 0.1 && Math.abs(speeds.omegaRadiansPerSecond) < 0.1;

        if (isStationary) {
            if (RobotState.getIntakeArm().intakeArm0AtTarget()) {
                movingToPush = !movingToPush;
                if (movingToPush) {
                    RobotState.getIntakeArm().intakeArmIO0.setPosition(IntakeArm.intakePush.get());
                } else {
                    RobotState.getIntakeArm().intakeArmIO0.setPosition(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS);
                }
            }
        } else {
            RobotState.getIntakeArm().intakeArmIO0.setPosition(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS);
            movingToPush = false;
        }
    }

    @Override
    public void end(boolean interrupted) {
        RobotState.getSpindexer().getIO().stop();
        RobotState.getFeeder().getIO().stop();
        RobotState.getIntakeArm().intakeArmIO0.setPosition(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS);
    }
}