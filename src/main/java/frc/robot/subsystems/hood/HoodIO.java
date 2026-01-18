package frc.robot.subsystems.hood;

import org.littletonrobotics.junction.AutoLog;

public interface HoodIO {
  @AutoLog
  class HoodIOInputs {
    public boolean connected = false;
    public double positionRads = 0.0;
    public double velocityRadsPerSec = 0.0;
    public double appliedVoltage = 0.0;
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

  public default void setPositionDegrees(double degrees) {
  };

  public default double getPositionDegrees() {
    return 0;
  };
}