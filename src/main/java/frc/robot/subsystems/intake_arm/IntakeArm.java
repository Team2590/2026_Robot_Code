package frc.robot.subsystems.intake_arm;

import org.littletonrobotics.junction.Logger;

import frc.robot.SubsystemConstants;
import frc.robot.util.SubsystemLogger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeArm extends SubsystemBase {
  public IntakeArmIO intakeArmIO0;
  public IntakeArmIO intakeArmIO1;
  private IntakeArmIOInputsAutoLogged inputs0 = new IntakeArmIOInputsAutoLogged();
  private IntakeArmIOInputsAutoLogged inputs1 = new IntakeArmIOInputsAutoLogged();

  public IntakeArm(IntakeArmIO intakeArmIO0, IntakeArmIO intakeArmIO1) {
    this.intakeArmIO0 = intakeArmIO0;
    this.intakeArmIO1 = intakeArmIO1;
  }

  @Override
  public void periodic() {
    intakeArmIO0.updateInputs(inputs0);
    intakeArmIO1.updateInputs(inputs1);
    Logger.processInputs("IntakeArm0", inputs0);
    Logger.processInputs("IntakeArm1", inputs1);
    SubsystemLogger.recordOwner("IntakeArm0", this);
  }

  private static final double ARM_TOLERANCE_DEG = 2.0; // tune later

  public boolean intakeArm0AtTarget() {
    return Math.abs(inputs0.positionDegrees - inputs0.targetDegrees) <= ARM_TOLERANCE_DEG;
  }

  public boolean intakeArm1AtTarget() {
    return Math.abs(inputs1.positionDegrees - inputs1.targetDegrees) <= ARM_TOLERANCE_DEG;
  }

  public double getIntakeArm0TargetDegrees() {
    return inputs0.targetDegrees;
  }

  public double getIntakeArm1TargetDegrees() {
    return inputs1.targetDegrees;
  }

  public Command setIntakeArm0Position(double positionDegrees) {
    return runOnce(() -> intakeArmIO0.setPosition(positionDegrees))
        .withName("Set IntakeArm0 Position (deg)");
  }

  public void setIntakeArm0(double positionDegrees) {
    intakeArmIO0.setPosition(positionDegrees);
  }

  public Command setIntakeArm1Position(double positionDegrees) {
    return runOnce(() -> intakeArmIO1.setPosition(positionDegrees))
        .withName("Set IntakeArm1 Position (deg)");
  }

// Intake 0
public Command deployIntake0Arm() {
  return setIntakeArm0Position(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS)
      .withName("Deploy Intake0 Arm");
}

public Command stowIntake0Arm() {
  return setIntakeArm0Position(SubsystemConstants.IntakeArm0ConstantsMilano.INTAKE_HOME_POS)
      .withName("Stow Intake0 Arm");
}

// Intake 1
public Command deployIntake1Arm() {
  return setIntakeArm1Position(SubsystemConstants.IntakeArm1ConstantsMilano.INTAKE_DOWN_POS)
      .withName("Deploy Intake1 Arm");
}

public Command stowIntake1Arm() {
  return setIntakeArm1Position(SubsystemConstants.IntakeArm1ConstantsMilano.INTAKE_HOME_POS)
      .withName("Stow Intake1 Arm");
}

public void setVoltage0(double voltage) {
  intakeArmIO0.setVoltage(voltage);
}

public double getCharacterizationVelocity0() {
return inputs0.velocityRotationsPerSecond;
}
}
