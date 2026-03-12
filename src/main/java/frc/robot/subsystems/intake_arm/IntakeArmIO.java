package frc.robot.subsystems.intake_arm;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeArmIO {
  @AutoLog
  public static class IntakeArmIOInputs {
    public boolean connected = false;
    public double positionDegrees = 0.0;
    public double targetDegrees = 0.0;
    public double velocityDegreesPerSec = 0.0;
    public double appliedVoltage = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double torqueCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
    public double velocityRadsPerSec = 0.0;
  }

  public void stop();

  public void setVoltage(double voltage);

  public void setPosition(double positionDegrees);

  public void updateInputs(IntakeArmIOInputs io);

  public void resetRotationCount();
}
