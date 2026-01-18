package frc.robot.subsystems.intake_arm;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeArmIO {
  @AutoLog
  public static class IntakeArmIOInputs {
    public boolean connected = false;
    public double positionRads = 0.0;
    public double velocityRadsPerSec = 0.0;
    public double appliedVoltage = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double torqueCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  public default void stop() {};

  public default void setVoltage(double voltage) {};

  public default void setPosition(double positionRotations) {};

  public default void updateInputs(IntakeArmIOInputs io) {};

  public default void resetRotationCount() {};
}
