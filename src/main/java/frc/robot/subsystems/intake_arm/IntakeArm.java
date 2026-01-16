package frc.robot.subsystems.intake_arm;

import org.littletonrobotics.junction.Logger;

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
    Logger.processInputs("Intake0", inputs0);
    Logger.processInputs("Intake1", inputs1);
  }

  public Command runIntake0Voltage(double voltage) {
    return runEnd(() -> intakeArmIO0.setVoltage(voltage), intakeArmIO0::stop)
        .withName("Run IntakeArm0 Voltage");
  }

  public Command runIntake1Voltage(double voltage) {
    return runEnd(() -> intakeArmIO1.setVoltage(voltage), intakeArmIO1::stop)
        .withName("Run IntakeArm1 Voltage");
  }

  public Command setIntake0Position(double position) {
    return runOnce(() -> intakeArmIO0.setPosition(position));
  }
}