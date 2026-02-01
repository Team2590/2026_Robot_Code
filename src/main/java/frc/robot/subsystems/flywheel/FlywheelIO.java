package frc.robot.subsystems.flywheel;

import org.littletonrobotics.junction.AutoLog;

public interface FlywheelIO {
  @AutoLog
  public static class FlywheelIOInputs {
    public boolean connected = false;
    public double targetRPM = 0;
    public double velocityRPM = 0.0;
    public double appliedVoltage = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double torqueCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  public default void stop() {};
  
  public default void updateInputs(FlywheelIOInputs io) {};

  public default void setRPM(double rpm) {};

  public void setRPMTuning();
}
