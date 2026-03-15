package frc.robot.subsystems.feeder;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Feeder extends SubsystemBase {
  public FeederIO io;
  private FeederIOInputsAutoLogged inputs = new FeederIOInputsAutoLogged();

  private final Timer periodicTimer = new Timer();
  private double periodicMinSeconds = Double.POSITIVE_INFINITY;
  private double periodicMaxSeconds = 0.0;
  private double periodicTotalSeconds = 0.0;
  private int periodicSamples = 0;

  public Feeder(FeederIO io) {
    this.io = io;
    periodicTimer.start();
  }

  @Override
  public void periodic() {
    periodicTimer.restart();

    io.updateInputs(inputs);
    Logger.processInputs("Feeder", inputs);

    double elapsed = periodicTimer.get();
    periodicMinSeconds = Math.min(periodicMinSeconds, elapsed);
    periodicMaxSeconds = Math.max(periodicMaxSeconds, elapsed);
    periodicTotalSeconds += elapsed;
    periodicSamples++;
    if (periodicSamples % 50 == 0) {
      double avg = periodicTotalSeconds / periodicSamples;
      Logger.recordOutput("Perf/FeederPeriodic/LastSeconds", elapsed);
      Logger.recordOutput("Perf/FeederPeriodic/MinSeconds", periodicMinSeconds);
      Logger.recordOutput("Perf/FeederPeriodic/MaxSeconds", periodicMaxSeconds);
      Logger.recordOutput("Perf/FeederPeriodic/AvgSeconds", avg);
    }
  }

  public Command runFeederVoltage(double voltage) {
    return run(() -> io.setVoltage(voltage));
  }

  public FeederIO getIO() {
    return io;
  }

  public double getVoltage() {
    return inputs.appliedVoltage;
  }
}
