package frc.robot.util;

public class ShootWhileMove {
  public static class ShootWhileMoveOutputs {
    public double flywheelRPM = 0.0;
    public double turretPositionDegrees = 0.0;
    public double hoodPositionDegrees = 0.0;
  }

  public static ShootWhileMoveOutputs updateOutputs() {
    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();
    return outputs;
  }
}
