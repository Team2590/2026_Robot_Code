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

  public Intake(IntakeIO intakeIO0, IntakeIO intakeIO1) {
    this.intakeIO0 = intakeIO0;
    this.intakeIO1 = intakeIO1;

    // Set default command to stop both intake motors
    setDefaultCommand(
        Commands.run(
            () -> {
              runIntake0Voltage(0.0);
              runIntake1Voltage(0.0);
            },
            this)
            .ignoringDisable(true)
            .withName("Intake Default Stop"));
  }

  @Override
  public void periodic() {
    intakeIO0.updateInputs(inputs0);
    intakeIO1.updateInputs(inputs1);
    Logger.processInputs("Intake0", inputs0);
    Logger.processInputs("Intake1", inputs1);
  }

  public void runIntake0Voltage(double voltage) {
    intakeIO0.setVoltage(voltage);
    // System.out.println("Running Intake 0 at "+voltage);
  }

  public void runIntake1Voltage(double voltage) {
    intakeIO1.setVoltage(voltage);
  }
}