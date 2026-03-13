package frc.robot.subsystems.feeder;

import org.littletonrobotics.junction.AutoLog;

public interface FeederIO {
  @AutoLog
  public static class FeederIOInputs {
    public boolean connected = false;
    public double targetRPM = 0.0;
    public double velocityRPM = 0.0;
    public double velocityRadsPerSec = 0.0;
    public double appliedVoltage = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double torqueCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  public void stop();

  public void setRPM(double rpm);

  public void setVoltage(double voltage);

  public void setRPMTuning();

  public void updateInputs(FeederIOInputs io);
}
