package frc.robot.subsystems.spindexer;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Spindexer extends SubsystemBase {
  public SpindexerIO io;
  private SpindexerIOInputsAutoLogged inputs = new SpindexerIOInputsAutoLogged();

  private final Timer periodicTimer = new Timer();
  private double periodicMinSeconds = Double.POSITIVE_INFINITY;
  private double periodicMaxSeconds = 0.0;
  private double periodicTotalSeconds = 0.0;
  private int periodicSamples = 0;

  public Spindexer(SpindexerIO io) {
    this.io = io;
    periodicTimer.start();
  }

  @Override
  public void periodic() {
    periodicTimer.restart();

    io.updateInputs(inputs);
    Logger.processInputs("Spindexer", inputs);

    double elapsed = periodicTimer.get();
    periodicMinSeconds = Math.min(periodicMinSeconds, elapsed);
    periodicMaxSeconds = Math.max(periodicMaxSeconds, elapsed);
    periodicTotalSeconds += elapsed;
    periodicSamples++;
    if (periodicSamples % 50 == 0) {
      double avg = periodicTotalSeconds / periodicSamples;
      Logger.recordOutput("Perf/SpindexerPeriodic/LastSeconds", elapsed);
      Logger.recordOutput("Perf/SpindexerPeriodic/MinSeconds", periodicMinSeconds);
      Logger.recordOutput("Perf/SpindexerPeriodic/MaxSeconds", periodicMaxSeconds);
      Logger.recordOutput("Perf/SpindexerPeriodic/AvgSeconds", avg);
    }
  }

  public Command runSpindexerVoltage(double voltage) {
    return run(() -> io.setVoltage(voltage));
  }

  public SpindexerIO getIO() {
    return io;
  }

  public double getVoltage() {
    return inputs.appliedVoltage;
  }
}
