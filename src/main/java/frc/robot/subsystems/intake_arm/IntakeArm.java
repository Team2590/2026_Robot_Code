package frc.robot.subsystems.intake_arm;

import org.littletonrobotics.junction.Logger;

import frc.robot.SubsystemConstants;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeArm extends SubsystemBase {
  public IntakeArmIO intakeArmIO;
  private IntakeArmIOInputsAutoLogged inputs = new IntakeArmIOInputsAutoLogged();

  public IntakeArm(IntakeArmIO intakeArmIO) {
    this.intakeArmIO = intakeArmIO;
  }

  @Override
  public void periodic() {
    intakeArmIO.updateInputs(inputs);
    Logger.processInputs("IntakeArm", inputs);
  }

  private static final double ARM_TOLERANCE_DEG = 2.0; // tune later

  public boolean intakeArmAtTarget() {
    return Math.abs(inputs.positionDegrees - inputs.targetDegrees) <= ARM_TOLERANCE_DEG;
  }

  public Command setIntakeArmPosition(double positionDegrees) {
    return runOnce(() -> intakeArmIO.setPosition(positionDegrees))
        .withName("Set IntakeArm Position (deg)");
  }

  public Command setIntakeArmPositionFF(double positionDegrees) {
    return runOnce(() -> intakeArmIO.setPositionWithFF(positionDegrees))
        .withName("Set IntakeArm Position (deg)");
  }

  public void setIntakeArm(double positionDegrees) {
    intakeArmIO.setPosition(positionDegrees);
  }

  public double getIntakeArmTargetDegrees() {
    return inputs.targetDegrees;
  }

// Intake 0
public Command deployIntakeArm() {
  return setIntakeArmPosition(SubsystemConstants.IntakeArmConstants.INTAKE_DOWN_POS)
      .withName("Deploy Intake Arm");
}

public Command deployIntakeArmWithFF() {
  return setIntakeArmPositionFF(SubsystemConstants.IntakeArmConstants.INTAKE_DOWN_POS)
      .withName("Deploy Intake Arm");
}

public Command stowIntakeArm() {
  return setIntakeArmPosition(SubsystemConstants.IntakeArmConstants.INTAKE_HOME_POS)
      .withName("Stow Intake Arm");
}

public void setVoltage(double voltage) {
  intakeArmIO.setVoltage(voltage);
}

public double getCharacterizationVelocity() {
return inputs.velocityRotationsPerSecond;
}
}
