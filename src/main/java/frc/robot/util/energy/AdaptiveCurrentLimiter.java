package frc.robot.util.energy;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import org.littletonrobotics.junction.Logger;

public class AdaptiveCurrentLimiter {
  private final BatteryEstimator battery = new BatteryEstimator();
  private final BreakerEstimator breaker = new BreakerEstimator();

  private double driveLimitAmps = CurrentLimits.DRIVE_MAX_AMPS;
  private double turnLimitAmps = CurrentLimits.TURN_MAX_AMPS;

  public double getDriveLimit() {
    return driveLimitAmps;
  }

  public double getTurnLimit() {
    return turnLimitAmps;
  }

  public void update(double otherCurrentAmps, double driveCurrentAmps, double turnCurrentAmps) {
    double measuredVoltage = RobotController.getBatteryVoltage();
    double totalCurrent = otherCurrentAmps + driveCurrentAmps + turnCurrentAmps;

    battery.update(totalCurrent, measuredVoltage);
    breaker.update(totalCurrent);
    double batteryMax = battery.calculateMaxCurrent(CurrentLimits.MIN_BROWNOUT_VOLTAGE);
    double breakerMax = breaker.calculateMaxCurrent();
    double currentBudgetAmps = Math.min(batteryMax * CurrentLimits.BUDGET_HEADROOM, breakerMax);

    double moduleBudget = Math.max(0.0, currentBudgetAmps - otherCurrentAmps) / 4.0;
    double minimumModuleAmps = CurrentLimits.DRIVE_MIN_AMPS + CurrentLimits.TURN_MIN_AMPS;
    double maximumModuleAmps = CurrentLimits.DRIVE_MAX_AMPS + CurrentLimits.TURN_MAX_AMPS;
    double t = MathUtil.clamp(
        (moduleBudget - minimumModuleAmps) / (maximumModuleAmps - minimumModuleAmps), 0.0, 1.0);
    double drivePerModule =
        Math.floor(
                (CurrentLimits.DRIVE_MIN_AMPS
                    + t * (CurrentLimits.DRIVE_MAX_AMPS - CurrentLimits.DRIVE_MIN_AMPS))
                    / 0.5)
            * 0.5;
    double turn =
        Math.floor(
                (CurrentLimits.TURN_MIN_AMPS
                    + t * (CurrentLimits.TURN_MAX_AMPS - CurrentLimits.TURN_MIN_AMPS))
                    / 0.5)
            * 0.5;

    driveLimitAmps = drivePerModule;
    turnLimitAmps = turn;

    Logger.recordOutput("AdaptiveLimits/BatteryMaxCurrent", batteryMax);
    Logger.recordOutput("AdaptiveLimits/BreakerMaxCurrent", breakerMax);
    Logger.recordOutput("AdaptiveLimits/BreakerHeat", breaker.getHeat());
    Logger.recordOutput("AdaptiveLimits/BreakerLimited", breaker.isLimited());
    Logger.recordOutput("AdaptiveLimits/Budget", currentBudgetAmps);
    Logger.recordOutput("AdaptiveLimits/TotalCurrent", totalCurrent);
    Logger.recordOutput("AdaptiveLimits/OtherCurrent", otherCurrentAmps);
    Logger.recordOutput("AdaptiveLimits/DriveCurrent", driveCurrentAmps);
    Logger.recordOutput("AdaptiveLimits/TurnCurrent", turnCurrentAmps);
    Logger.recordOutput("AdaptiveLimits/BudgetShortfall",
        Math.max(0.0, otherCurrentAmps + 4.0 * minimumModuleAmps - currentBudgetAmps));
    Logger.recordOutput("AdaptiveLimits/DriveLimit", driveLimitAmps);
    Logger.recordOutput("AdaptiveLimits/TurnLimit", turnLimitAmps);
  }
}
