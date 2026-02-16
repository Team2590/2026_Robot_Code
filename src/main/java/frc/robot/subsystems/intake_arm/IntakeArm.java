package frc.robot.subsystems.intake_arm;

import org.littletonrobotics.junction.Logger;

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
  }

  private static final double ARM_TOLERANCE_DEG = 2.0; // tune later

  public boolean intakeArm0AtTarget() {
    return Math.abs(inputs0.positionDegrees - inputs0.targetDegrees) <= ARM_TOLERANCE_DEG;
  }

  public boolean intakeArm1AtTarget() {
    return Math.abs(inputs1.positionDegrees - inputs1.targetDegrees) <= ARM_TOLERANCE_DEG;
  }

  public void setPosition0(double positionDegrees) {
    intakeArmIO0.setPosition(positionDegrees);
  }

  public void setPosition1(double positionDegrees) {
    intakeArmIO1.setPosition(positionDegrees);
  }

  public double getPosition0() {
    return inputs0.positionDegrees;
  }

  public double getPosition1() {
    return inputs1.positionDegrees;
  }
}
