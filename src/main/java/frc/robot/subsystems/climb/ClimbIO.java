package frc.robot.subsystems.climb;

import org.littletonrobotics.junction.AutoLog;

public interface ClimbIO {
  @AutoLog
  class ClimbIOInputs {
    public boolean connectedLeader = false;
    public boolean connectedFollower = false;

    public double positionDegrees = 0.0;
    public double velocityDegreesPerSec = 0.0;

    public double targetDegrees = 0.0;

    public double rotationCountLeader = 0.0;
    public double rotationCountFollower = 0.0;

    public double appliedVoltageLeader = 0.0;
    public double supplyCurrentAmpsLeader = 0.0;
    public double torqueCurrentAmpsLeader = 0.0;
    public double statorCurrentAmpsLeader = 0.0;
    public double tempCelsiusLeader = 0.0;

    public double appliedVoltageFollower = 0.0;
    public double supplyCurrentAmpsFollower = 0.0;
    public double torqueCurrentAmpsFollower = 0.0;
    public double statorCurrentAmpsFollower = 0.0;
    public double tempCelsiusFollower = 0.0;
  }

  void updateInputs(ClimbIOInputs inputs);

  void stop();

  void resetRotationCount();

  void setVoltage(double voltage);

  void setPositionDegrees(double degrees);
}
