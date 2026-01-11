package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Intake extends SubsystemBase {
  public IntakeIO intakeIO;
  private IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

  @Override
  public void periodic() {
    intakeIO.updateInputs(inputs);
    // Logger.processInputs("Intake", inputs);
    // intakeDisconnected.set(!intakeInputs.connected);
  }

  public Command runIntakeVoltage(double voltage) {
    return runEnd(() -> intakeIO.setVoltage(voltage), intakeIO::stop)
        .withName("Run Intake Voltage");
  }
}