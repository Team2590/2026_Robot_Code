package frc.robot.subsystems.objectdetection;

import edu.wpi.first.math.geometry.Pose2d;
import org.littletonrobotics.junction.AutoLog;

public interface FuelDetectionIO {
  @AutoLog
  public static class FuelDetectionIOInputs {
    public Pose2d[] fuelPoses = new Pose2d[0];
    public double[] fuelConfidences = new double[0];
    public int totalFuelCount = 0;
  }

  public default void updateInputs(FuelDetectionIOInputs inputs) {
  }
}