package frc.robot.subsystems.intake_arm;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.controls.PositionDutyCycle;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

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
  }

  public Command runIntakeArm0Voltage(double voltage) {
    return runEnd(() -> intakeArmIO0.setVoltage(voltage), intakeArmIO0::stop)
        .withName("Run IntakeArm0 Voltage");
  }

  public Command runIntakeArm1Voltage(double voltage) {
    return runEnd(() -> intakeArmIO1.setVoltage(voltage), intakeArmIO1::stop)
        .withName("Run IntakeArm1 Voltage");
  }

  public Command setIntakeArm0Position(double positionDegrees) {
    return runOnce(() -> intakeArmIO0.setPosition(positionDegrees))
        .withName("Set IntakeArm0 Position (deg)");
  }

  public Command setIntakeArm1Position(double positionDegrees) {
    return runOnce(() -> intakeArmIO1.setPosition(positionDegrees))
        .withName("Set IntakeArm1 Position (deg)");
  }

// Intake 0 semantic commands
public Command deployIntake0Arm() {
  return setIntakeArm0Position(Constants.IntakeArm0ConstantsMilano.INTAKE_DOWN_POS)
      .withName("Deploy Intake0 Arm");
}

public Command stowIntake0Arm() {
  return setIntakeArm0Position(Constants.IntakeArm0ConstantsMilano.INTAKE_HOME_POS)
      .withName("Stow Intake0 Arm");
}

// Intake 1 semantic commands
public Command deployIntake1Arm() {
  return setIntakeArm1Position(Constants.IntakeArm1ConstantsMilano.INTAKE_DOWN_POS)
      .withName("Deploy Intake1 Arm");
}

public Command stowIntake1Arm() {
  return setIntakeArm1Position(Constants.IntakeArm1ConstantsMilano.INTAKE_HOME_POS)
      .withName("Stow Intake1 Arm");
}

private static final double ARM_TOLERANCE_DEG = 2.0; // tune later

public boolean intakeArm0AtTarget() {
  return Math.abs(inputs0.positionDegrees - inputs0.targetDegrees) <= ARM_TOLERANCE_DEG;
}

public boolean intakeArm1AtTarget() {
  return Math.abs(inputs1.positionDegrees - inputs1.targetDegrees) <= ARM_TOLERANCE_DEG;
}


}