package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  @AutoLog
  public static class ShooterIOInputs {
    public boolean flywheelConnected = false;
    public boolean feederConnected = false;
    
    // Flywheel motor (top and bottom wheels)
    public double flywheelPositionRads = 0.0;
    public double flywheelVelocityRadsPerSec = 0.0;
    public double flywheelAppliedVoltage = 0.0;
    public double flywheelSupplyCurrentAmps = 0.0;
    public double flywheelTorqueCurrentAmps = 0.0;
    public double flywheelTempCelsius = 0.0;
    
    // Feeder/hopper motor
    public double feederPositionRads = 0.0;
    public double feederVelocityRadsPerSec = 0.0;
    public double feederAppliedVoltage = 0.0;
    public double feederSupplyCurrentAmps = 0.0;
    public double feederTorqueCurrentAmps = 0.0;
    public double feederTempCelsius = 0.0;
    
    // State tracking
    public boolean algaeInHopper = false;
    public int shotsFired = 0;
  }

  /** Update inputs from hardware or simulation */
  public void updateInputs(ShooterIOInputs inputs);

  /** Set flywheel voltage (-12 to 12V) */
  public void setFlywheelVoltage(double voltage);

  /** Set feeder voltage (-12 to 12V) */
  public void setFeederVoltage(double voltage);

  /** Stop all motors */
  public void stop();

  /** Reset shot counter */
  public void resetShotCounter();
}
