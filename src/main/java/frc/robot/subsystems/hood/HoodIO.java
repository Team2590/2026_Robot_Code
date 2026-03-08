package frc.robot.subsystems.hood;

import org.littletonrobotics.junction.AutoLog;

public interface HoodIO {
  @AutoLog
  class HoodIOInputs {
    public boolean connected = false;
    public double positionDegrees = 15.0;
    public double velocityDegreesPerSec = 0.0;
    public double velocityRotationsPerSec = 0.0;
    public double appliedVoltage = 0.0;
    public double targetDegrees = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double torqueCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  public void updateInputs(HoodIOInputs inputs);

  public void stop();

  public void resetRotationCount();

  public void setPositionDegrees(double degrees);

  public void setPositionDegreesTuning();

  public void setVoltage(double volts);
}