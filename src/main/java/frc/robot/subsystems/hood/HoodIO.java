package frc.robot.subsystems.hood;

import frc.robot.PhysicalConstants;

import org.littletonrobotics.junction.AutoLog;

public interface HoodIO {
  @AutoLog
  class HoodIOInputs {
    public boolean connected = false;
    public double positionDegrees = PhysicalConstants.HOOD_MIN;
    public double velocityDegreesPerSec = 0.0;
    public double appliedVoltage = 0.0;
    public double targetDegrees = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double torqueCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  public default void updateInputs(HoodIOInputs inputs) {
  };

  public default void stop() {
  };

  public default void resetRotationCount() {
  };

  public void setPositionDegrees(double degrees);
}