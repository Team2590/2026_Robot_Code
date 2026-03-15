package frc.robot.subsystems.flywheel;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Flywheel extends SubsystemBase {
  public FlywheelIO flywheelIO;
  private FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();

  private final Timer periodicTimer = new Timer();
  private double periodicMinSeconds = Double.POSITIVE_INFINITY;
  private double periodicMaxSeconds = 0.0;
  private double periodicTotalSeconds = 0.0;
  private int periodicSamples = 0;

  public Flywheel(FlywheelIO flywheelIO) {
    this.flywheelIO = flywheelIO;
    periodicTimer.start();
  }

  @Override
  public void periodic() {
    periodicTimer.restart();

    flywheelIO.updateInputs(inputs);
    Logger.processInputs("Flywheel", inputs);

    double elapsed = periodicTimer.get();
    periodicMinSeconds = Math.min(periodicMinSeconds, elapsed);
    periodicMaxSeconds = Math.max(periodicMaxSeconds, elapsed);
    periodicTotalSeconds += elapsed;
    periodicSamples++;
    if (periodicSamples % 50 == 0) {
      double avg = periodicTotalSeconds / periodicSamples;
      Logger.recordOutput("Perf/FlywheelPeriodic/LastSeconds", elapsed);
      Logger.recordOutput("Perf/FlywheelPeriodic/MinSeconds", periodicMinSeconds);
      Logger.recordOutput("Perf/FlywheelPeriodic/MaxSeconds", periodicMaxSeconds);
      Logger.recordOutput("Perf/FlywheelPeriodic/AvgSeconds", avg);
    }
  }

  public void runFlywheelRPM(double rpm) {
    flywheelIO.setRPM(rpm);
  }

  public double getRPM() {
    return inputs.velocityRPM;
  }

  public boolean atTarget() {
    double tolerance = 50;
    return Math.abs(inputs.targetRPM - inputs.velocityRPM) <= tolerance;
  }

  public FlywheelIO getIO() {
    return flywheelIO;
  }
}