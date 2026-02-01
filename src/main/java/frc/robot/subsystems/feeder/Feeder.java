package frc.robot.subsystems.feeder;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Feeder extends SubsystemBase {
  public FeederIO io;
  private FeederIOInputsAutoLogged inputs = new FeederIOInputsAutoLogged();

  public Feeder(FeederIO io) {
    this.io = io;

    // Set default command to stop the feeder
    setDefaultCommand(
        Commands.run(
            () -> runFeederVoltage(0.0),
            this)
            .ignoringDisable(true)
            .withName("Feeder Default Stop"));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Feeder", inputs);
  }

  public void runFeederVoltage(double voltage) {
    io.setVoltage(voltage);
  }
}
