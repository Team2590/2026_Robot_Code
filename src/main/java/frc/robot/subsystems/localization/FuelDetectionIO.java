package frc.robot.subsystems.localization;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

public interface FuelDetectionIO {
  @AutoLog
  public static class FuelDetectionIOInputs {
    public double fuelYaws[];
    public Pose2d fuelPoses[];
    public int numTargets[];
  }

  public void updateInputs(FuelDetectionIOInputs inputs);
}