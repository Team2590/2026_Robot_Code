package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.subsystems.intake_arm.IntakeArm;

public class IntakeArmDefaultCommand extends Command {
  private static final double STATIONARY_THRESHOLD_MPS = 0.1;

  public IntakeArmDefaultCommand() {
    addRequirements(RobotState.getIntakeArm());
  }

  @Override
  public void execute() {
    if (isShooting() && isStationary()) {
      RobotState.getIntakeArm().intakeArmIO0.setPosition(IntakeArm.intakePush.get());
    } else {
      RobotState.getIntakeArm().intakeArmIO0.setPosition(
          SubsystemConstants.IntakeArm0ConstantsMedusa.INTAKE_HOME_POS);
    }
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getIntakeArm().intakeArmIO0.setPosition(
        SubsystemConstants.IntakeArm0ConstantsMedusa.INTAKE_HOME_POS);
  }

  private boolean isShooting() {
    return RobotState.getFeeder().getVoltage() > 0;
  }

  private boolean isStationary() {
    ChassisSpeeds speeds = RobotState.getDrive().getChassisSpeeds();
    double linearSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    return linearSpeed < STATIONARY_THRESHOLD_MPS;
  }
}
