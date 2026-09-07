package frc.robot.util.energy;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import org.littletonrobotics.junction.Logger;

public class AdaptiveCurrentLimiter {
  private final BatteryEstimator battery = new BatteryEstimator();

  private double driveLimitAmps = CurrentLimits.DRIVE_MAX_AMPS;
  private double turnLimitAmps = CurrentLimits.TURN_MAX_AMPS;

  public double getDriveLimit() {
    return driveLimitAmps;
  }

  public double getTurnLimit() {
    return turnLimitAmps;
  }

  public void update(double otherCurrentAmps, double driveCurrentAmps) {
    double measuredVoltage = RobotController.getBatteryVoltage();
    double totalCurrent = otherCurrentAmps + driveCurrentAmps;

    battery.update(totalCurrent, measuredVoltage);
    double batteryMax = battery.calculateMaxCurrent(CurrentLimits.MIN_BROWNOUT_VOLTAGE);
    double budget = Math.min(batteryMax * CurrentLimits.BUDGET_HEADROOM, CurrentLimits.MAX_BUDGET_AMPS);

    double driveBudget = Math.max(0.0, budget - otherCurrentAmps);
    double drivePerModule =
        Math.floor(
                MathUtil.clamp(
                        driveBudget / 4.0,
                        CurrentLimits.DRIVE_MIN_AMPS,
                        CurrentLimits.DRIVE_MAX_AMPS)
                    / 0.5)
            * 0.5;
    
    double t =
        (drivePerModule - CurrentLimits.DRIVE_MIN_AMPS)
            / (CurrentLimits.DRIVE_MAX_AMPS - CurrentLimits.DRIVE_MIN_AMPS);
    double turn =
        MathUtil.clamp(
            CurrentLimits.TURN_MIN_AMPS
                + t * (CurrentLimits.TURN_MAX_AMPS - CurrentLimits.TURN_MIN_AMPS),
            CurrentLimits.TURN_MIN_AMPS,
            CurrentLimits.TURN_MAX_AMPS);

    driveLimitAmps = drivePerModule;
    turnLimitAmps = turn;

    Logger.recordOutput("AdaptiveLimits/BatteryMaxCurrent", batteryMax);
    Logger.recordOutput("AdaptiveLimits/Budget", budget);
    Logger.recordOutput("AdaptiveLimits/OtherCurrent", otherCurrentAmps);
    Logger.recordOutput("AdaptiveLimits/DriveCurrent", driveCurrentAmps);
    Logger.recordOutput("AdaptiveLimits/DriveLimit", driveLimitAmps);
    Logger.recordOutput("AdaptiveLimits/TurnLimit", turnLimitAmps);
  }
}
