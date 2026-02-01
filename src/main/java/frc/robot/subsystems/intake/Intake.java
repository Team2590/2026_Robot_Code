package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Intake extends SubsystemBase {
  public IntakeIO intakeIO0;
  public IntakeIO intakeIO1;
  private IntakeIOInputsAutoLogged inputs0 = new IntakeIOInputsAutoLogged();
  private IntakeIOInputsAutoLogged inputs1 = new IntakeIOInputsAutoLogged();
  private boolean disabled0 = true;
  private boolean disabled1 = true;

  public Intake(IntakeIO intakeIO0, IntakeIO intakeIO1) {
    this.intakeIO0 = intakeIO0;
    this.intakeIO1 = intakeIO1;
  }

  @Override
  public void periodic() {
    intakeIO0.updateInputs(inputs0);
    intakeIO1.updateInputs(inputs1);
    Logger.processInputs("Intake0", inputs0);
    Logger.processInputs("Intake1", inputs1);
  }

  public Command runIntake0Voltage(double voltage) {
    if (disabled0)
      return Commands.none();

    return runOnce(() -> intakeIO0.setVoltage(voltage));
  }

  public Command runIntake1Voltage(double voltage) {
    if (disabled1)
      return Commands.none();

    return runOnce(() -> intakeIO1.setVoltage(voltage));
  }

  public IntakeIO getIO0() {
    return intakeIO0;
  }

  public IntakeIO getIO1() {
    return intakeIO1;
  }

  public double getVoltage0() {
    return inputs0.appliedVoltage;
  }

  public double getVoltage1() {
    return inputs1.appliedVoltage;
  }

  public Command enable0() {
    return runOnce(() -> disabled0 = false);
  }

  public Command enable1() {
    return runOnce(() -> disabled1 = false);
  }

  public Command disable0() {
    return runOnce(() -> disabled0 = true);
  }

  public Command disable1() {
    return runOnce(() -> disabled1 = true);
  }

  public boolean isDisabled0() {
    return disabled0;
  }

  public boolean isDisabled1() {
    return disabled1;
  }
}
