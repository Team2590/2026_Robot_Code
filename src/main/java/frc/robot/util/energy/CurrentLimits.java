package frc.robot.util.energy;

public final class CurrentLimits {
  public static final double DRIVE_MIN_AMPS = 5.0;
  public static final double DRIVE_MAX_AMPS = 50.0;
  public static final double TURN_MIN_AMPS = 5.0;
  public static final double TURN_MAX_AMPS = 20.0;

  public static final double MIN_BROWNOUT_VOLTAGE = 7.0;
  public static final double MAX_BUDGET_AMPS = 200.0;
  public static final double BUDGET_HEADROOM = 0.9;

  public static final double BREAKER_RATED_AMPS = 120.0;
  public static final double BREAKER_THERMAL_TIME_SECONDS = 60.0;
  public static final double BREAKER_LIMIT_HEAT = 0.8;
  public static final double BREAKER_LIMIT_BUDGET_AMPS = 80.0;
}
