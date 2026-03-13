package frc.robot.subsystems.feeder;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Feeder extends SubsystemBase {
  public FeederIO io;
  private FeederIOInputsAutoLogged inputs = new FeederIOInputsAutoLogged();

  public Feeder(FeederIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Feeder", inputs);
  }

  public Command runFeederVoltage(double voltage) {
    return run(() -> io.setVoltage(voltage));
  }

  public Command runFeederRPM(double rpm) {
    return run(() -> io.setRPM(rpm));
  }

  public FeederIO getIO() {
    return io;
  }

  public double getVoltage() {
    return inputs.appliedVoltage;
  }

  public double getRPM() {
    return inputs.velocityRPM;
  }
}
