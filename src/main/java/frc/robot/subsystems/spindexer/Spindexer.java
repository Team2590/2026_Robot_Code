package frc.robot.subsystems.spindexer;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Spindexer extends SubsystemBase {
  public SpindexerIO io;
  private SpindexerIOInputsAutoLogged inputs = new SpindexerIOInputsAutoLogged();

  public Spindexer(SpindexerIO io) {
    this.io = io;

    // Set default command to stop the spindexer
    setDefaultCommand(
        Commands.run(
            () -> runSpindexerVoltage(0.0),
            this)
            .ignoringDisable(true)
            .withName("Spindexer Default Stop"));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Spindexer", inputs);
  }

  public void runSpindexerVoltage(double voltage) {
    io.setVoltage(voltage);
  }
}