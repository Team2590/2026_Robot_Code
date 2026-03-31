package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;

public class IntakeJiggle extends Command {
    private double resetTime = 0.0;

    public IntakeJiggle() {
        addRequirements(RobotState.getIntakeArm());
    }

    @Override
    public void initialize() {
        resetTime = 0.0;
    }

    @Override
    public void execute() {
        ChassisSpeeds speeds = RobotState.getDrive().getChassisSpeeds();
        double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
        if (speed < 0.1 && (Timer.getTimestamp() >= resetTime || resetTime == 0.0)) {
            if (RobotState.getIntakeArm().getIntakeArm0TargetDegrees() == SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_JIGGLE_UP) {
                RobotState.getIntakeArm().setIntakeArm0(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_JIGGLE_DOWN);
                resetTime = Timer.getTimestamp() + 0.5;
            } else {
                RobotState.getIntakeArm().setIntakeArm0(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_JIGGLE_UP);
                resetTime = Timer.getTimestamp() + 0.5;
            }
        } 
        else if (DriverStation.isAutonomous() && (Timer.getTimestamp() >= resetTime || resetTime == 0.0)){
            if (RobotState.getIntakeArm().getIntakeArm0TargetDegrees() == SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_JIGGLE_UP) {
                RobotState.getIntakeArm().setIntakeArm0(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_JIGGLE_DOWN);
                resetTime = Timer.getTimestamp() + 0.5;
            } else {
                RobotState.getIntakeArm().setIntakeArm0(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_JIGGLE_UP);
                resetTime = Timer.getTimestamp() + 0.5;
            }
        }
        else if (speed > 0.1 && !DriverStation.isAutonomous()) {
            RobotState.getIntakeArm().setIntakeArm0(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS);
        }
    }

    @Override
    public void end(boolean interrupted) {
        RobotState.getIntakeArm().setIntakeArm0(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS);
    }
}
