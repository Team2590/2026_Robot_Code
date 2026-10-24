package frc.robot.util.energy;

/**
 * Approximate thermal model of the main breaker. Heat is normalized so 1.0 represents
 * the estimated trip point. Parameters must be calibrated against the installed breaker.
 */
public class BreakerEstimator {
  private double heat = 0.0;
  private boolean limited = false;

  /** Update every loop, including while disabled; disabling does not reset breaker heat. */
  public void update(double totalCurrentAmps) {
    double ratio = totalCurrentAmps / CurrentLimits.BREAKER_RATED_AMPS;
    // Exact integration of dH/dt = ((I / Irated)^2 - H) / tau for constant I.
    // Unlike an unbounded I^2*t sum, this includes cooling and permits steady low loads.
    double response = -Math.expm1(-0.02 / CurrentLimits.BREAKER_THERMAL_TIME_SECONDS);
    heat += (ratio * ratio - heat) * response;

    if (heat >= CurrentLimits.BREAKER_LIMIT_HEAT) {
      limited = true;
    }
  }

  public double getHeat() {
    return heat;
  }

  public boolean isLimited() {
    return limited;
  }

  public double calculateMaxCurrent() {
    // Once triggered, keep the reduced budget for the lifetime of this estimator.
    return limited
        ? CurrentLimits.BREAKER_LIMIT_BUDGET_AMPS
        : CurrentLimits.MAX_BUDGET_AMPS;
  }
}
