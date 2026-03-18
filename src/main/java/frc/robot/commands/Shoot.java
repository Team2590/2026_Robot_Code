package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.subsystems.intake_arm.IntakeArm;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotZone.Zones;
import frc.robot.util.AllianceShiftUtil;

public class Shoot extends Command {
    private boolean movingToPush = true;
    private boolean wasAtTarget = false;

    public Shoot() {
        addRequirements(RobotState.getSpindexer(), RobotState.getFeeder());
    }

    @Override
    public void initialize() {
        movingToPush = true;
        wasAtTarget = false;
        RobotState.getIntakeArm().intakeArmIO0.setPosition(IntakeArm.intakePush.get());
    }

    @Override
    public void execute() {
        if (!RobotState.getTurret().atTarget()) {
            RobotState.getSpindexer().getIO().stop();
            RobotState.getFeeder().getIO().stop();
        } else if ((RobotZone.getZone().equals(Zones.ALLIANCE) && AllianceShiftUtil.getShiftInfo().hubActive())
                || (RobotZone.getZone().equals(Zones.DEPOT) || RobotZone.getZone().equals(Zones.OUTPOST))) {
            RobotState.getSpindexer().getIO().setVoltage(SubsystemConstants.SpindexerConstants.SPINDEXER_VOLTAGE);
            RobotState.getFeeder().getIO().setVoltage(SubsystemConstants.FeederConstants.FEEDER_VOLTAGE);
        } else {
            RobotState.getSpindexer().getIO().stop();
            RobotState.getFeeder().getIO().stop();
        }

        // Intake arm cycling (rising-edge detection on atTarget)
        ChassisSpeeds speeds = RobotState.getDrive().getChassisSpeeds();
        boolean isStationary = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) < 0.1
                && Math.abs(speeds.omegaRadiansPerSecond) < 0.1;
        boolean atTarget = RobotState.getIntakeArm().intakeArm0AtTarget();

        if (isStationary) {
            if (atTarget && !wasAtTarget) {
                movingToPush = !movingToPush;
                if (movingToPush) {
                    RobotState.getIntakeArm().intakeArmIO0.setPosition(IntakeArm.intakePush.get());
                } else {
                    RobotState.getIntakeArm().intakeArmIO0.setPosition(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS);
                }
            }
            wasAtTarget = atTarget;
        } else {
            RobotState.getIntakeArm().intakeArmIO0.setPosition(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS);
            movingToPush = false;
            wasAtTarget = false;
        }
    }

    @Override
    public void end(boolean interrupted) {
        RobotState.getSpindexer().getIO().stop();
        RobotState.getFeeder().getIO().stop();
        RobotState.getIntakeArm().intakeArmIO0
                .setPosition(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS);
    }
}
