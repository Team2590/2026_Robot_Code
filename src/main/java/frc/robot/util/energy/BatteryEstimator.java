package frc.robot.util.energy;

import edu.wpi.first.math.MathUtil;
import org.littletonrobotics.junction.Logger;

// Model: V = OCV - I*R.
public class BatteryEstimator {
  private static final double RESISTANCE_OHMS = 0.015;
  private static final double LIGHT_LOAD_AMPS = 20.0;
  private static final double FILTER_GAIN = 0.001;
  
  private double ocv = 12.6;
  
  public BatteryEstimator() {
    setInitialVoltage(12.5, 0.0);
  }

  public void setInitialVoltage(double initialVoltage, double initialCurrent) {
    ocv = MathUtil.clamp(initialVoltage + initialCurrent * RESISTANCE_OHMS, 11.5, 13.2);
  }

  public double calculateMaxCurrent(double minVoltageThreshold) {
    return Math.max(0.0, (ocv - minVoltageThreshold) / RESISTANCE_OHMS);
  }

  public void update(double current, double measuredVoltage) {
    if (current < LIGHT_LOAD_AMPS) {
      double observedOcv = measuredVoltage + current * RESISTANCE_OHMS;
      ocv += FILTER_GAIN * (observedOcv - ocv);
      ocv = MathUtil.clamp(ocv, 11.5, 13.2);
    }

    Logger.recordOutput("BatteryModel/EstimatedVoltage", ocv - current * RESISTANCE_OHMS);
    Logger.recordOutput("BatteryModel/OCV", ocv);
  }
}
