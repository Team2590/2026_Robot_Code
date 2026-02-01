package frc.robot.subsystems.spindexer;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Spindexer extends SubsystemBase {
  public SpindexerIO io;
  private SpindexerIOInputsAutoLogged inputs = new SpindexerIOInputsAutoLogged();
  private boolean disabled = false;

  public Spindexer(SpindexerIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Spindexer", inputs);
  }

  public Command runSpindexerVoltage(double voltage) {
    if (disabled)
      return Commands.none();

    return runOnce(() -> io.setVoltage(voltage));
  }

  public SpindexerIO getIO() {
    return io;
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
