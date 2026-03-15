package frc.robot.subsystems.hood;

import org.littletonrobotics.junction.Logger;

import frc.robot.PhysicalConstants;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Hood extends SubsystemBase {
  private final HoodIO io;
  private HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();

  private final Timer periodicTimer = new Timer();
  private double periodicMinSeconds = Double.POSITIVE_INFINITY;
  private double periodicMaxSeconds = 0.0;
  private double periodicTotalSeconds = 0.0;
  private int periodicSamples = 0;

  public Hood(HoodIO io) {
    this.io = io;
    periodicTimer.start();
  }

  @Override
  public void periodic() {
    periodicTimer.restart();

    io.updateInputs(inputs);
    Logger.processInputs("Hood", inputs);

    double elapsed = periodicTimer.get();
    periodicMinSeconds = Math.min(periodicMinSeconds, elapsed);
    periodicMaxSeconds = Math.max(periodicMaxSeconds, elapsed);
    periodicTotalSeconds += elapsed;
    periodicSamples++;
    if (periodicSamples % 50 == 0) {
      double avg = periodicTotalSeconds / periodicSamples;
      Logger.recordOutput("Perf/HoodPeriodic/LastSeconds", elapsed);
      Logger.recordOutput("Perf/HoodPeriodic/MinSeconds", periodicMinSeconds);
      Logger.recordOutput("Perf/HoodPeriodic/MaxSeconds", periodicMaxSeconds);
      Logger.recordOutput("Perf/HoodPeriodic/AvgSeconds", avg);
    }
  }

  public void setPositionDegrees(double degrees) {
    double limitDegrees = Math.max(PhysicalConstants.HOOD_MIN, Math.min(degrees, PhysicalConstants.HOOD_MAX));
    io.setPositionDegrees(limitDegrees);
  }

  public void setVoltage(double voltage) {
    io.setVoltage(voltage);
  }

  public double getCharacterizationVelocity() {
    return inputs.velocityRotationsPerSec;
  }

  public boolean atTarget() {
    double targetDegrees = inputs.targetDegrees;
    return Math.abs(inputs.positionDegrees - targetDegrees) <= 0.1;
  }

  public HoodIO getIO() {
    return io;
  }

  public double getPositionDegrees() {
    return inputs.positionDegrees;
  }

  public Rotation3d getHoodRotation3d() {
    return new Rotation3d(Units.degreesToRadians(getPositionDegrees()), 0, 0);
  }
}
