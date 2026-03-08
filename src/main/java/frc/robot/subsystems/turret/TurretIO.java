package frc.robot.subsystems.turret;

import org.littletonrobotics.junction.AutoLog;

public interface TurretIO {
  @AutoLog
  static class TurretIOInputs {
    public boolean connected = false;
    public double positionDegrees = 0.0;
    public double velocityDegreesPerSec = 0.0;
    public double velocityRotationsPerSec = 0.0;
    public double appliedVoltage = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double torqueCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
    public double targetDegrees = 0.0;
    public boolean potentiometerConnected = false;
    public double potentiometerPositionDegrees = 0.0;
  }

  public void stop();

  public void setPositionDegrees(double positionDegrees);

  public void updateInputs(TurretIOInputs inputs);

  public void resetRotationCount();

  public void resetPositionDegreesAbsolute(double positionDegrees);

  public void setPositionDegreesTuning();

  public void setVoltage(double voltage);
}
