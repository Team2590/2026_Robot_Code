package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Intake extends SubsystemBase {
  public IntakeIO intakeIO0;
  public IntakeIO intakeIO1;
  private IntakeIOInputsAutoLogged inputs0 = new IntakeIOInputsAutoLogged();
  private IntakeIOInputsAutoLogged inputs1 = new IntakeIOInputsAutoLogged();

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
    return runEnd(() -> intakeIO0.setVoltage(voltage), intakeIO0::stop)
        .withName("Run Intake0 Voltage");
  }

  public Command runIntake1Voltage(double voltage) {
    return runEnd(() -> intakeIO1.setVoltage(voltage), intakeIO1::stop)
        .withName("Run Intake1 Voltage");
  }

  public void runIntake0VoltageMethod(double voltage) {
    intakeIO0.setVoltage(voltage);
  }

  public void runIntake1VoltageMethod(double voltage) {
    intakeIO0.setVoltage(voltage);
  }
}