package frc.robot.subsystems.spindexer;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Spindexer extends SubsystemBase {
  public SpindexerIO io;
  private SpindexerIOInputsAutoLogged inputs = new SpindexerIOInputsAutoLogged();

  public Spindexer(SpindexerIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Spindexer", inputs);
  }

  public Command runSpindexerVoltage(double voltage) {
    return runEnd(() -> io.setVoltage(voltage), io::stop)
        .withName("Run Spindexer Voltage");
  }

  public void runSpindexerVoltageMethod(double voltage) {
    io.setVoltage(voltage);
  }
}