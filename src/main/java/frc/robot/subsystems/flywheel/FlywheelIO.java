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
    public double batteryVoltage = 0.0;
  }

  public void stop();

  public void updateInputs(FlywheelIOInputs io);

  public void setRPM(double rpm);

  public void setVoltage(double volts);

  public void setCurrent(double amps);

  public void setRPMTuning();
}
