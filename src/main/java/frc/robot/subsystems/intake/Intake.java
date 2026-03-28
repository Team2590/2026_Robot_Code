package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.Logger;

import frc.robot.util.SubsystemLogger;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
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
    SubsystemLogger.recordOwner("Intake0", this);
  }

  public Command runIntake0Voltage(double voltage) {
    return run(() -> intakeIO0.setVoltage(voltage));
  }

  public Command runIntake1Voltage(double voltage) {
    return run(() -> intakeIO1.setVoltage(voltage));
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
}
