package frc.robot.subsystems.feeder;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Feeder extends SubsystemBase {
  public FeederIO io;
  private FeederIOInputsAutoLogged inputs = new FeederIOInputsAutoLogged();
  private boolean disabled = true;

  public Feeder(FeederIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Feeder", inputs);
  }

  public Command runFeederRPM(double rpm) {
    if (disabled)
      return Commands.none();

    return runOnce(() -> io.setRPM(rpm));
  }

  public FeederIO getIO() {
    return io;
  }

  public double getVelocityRPM() {
    return inputs.velocityRPM;
  }

  public double getVoltage() {
    return inputs.appliedVoltage;
  }

  public Command enable() {
    return runOnce(() -> disabled = false);
  }

  public Command disable() {
    return runOnce(() -> disabled = true);
  }

  public boolean isDisabled() {
    return disabled;
  }
}
