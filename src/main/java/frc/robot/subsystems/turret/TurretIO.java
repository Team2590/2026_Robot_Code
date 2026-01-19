package frc.robot.subsystems.turret;

import org.littletonrobotics.junction.AutoLog;

public interface TurretIO {
  @AutoLog
  static class TurretIOInputs {
    public boolean connected = false;
    public double positionRads = 0.0;
    public double velocityRadsPerSec = 0.0;
    public double appliedVoltage = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double torqueCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  public default void stop() {
  };

  public default void setPositionDegrees(double positionDegrees) {
  };

  public default double getPositionDegrees() {
    return 0;
  };

  public default void updateInputs(TurretIOInputs inputs) {
  };

  public default void resetRotationCount() {
  };

  public default void setVoltage(double volts){
  };
}
