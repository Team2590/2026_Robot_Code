package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

public interface FuelDetectionIO {
  @AutoLog
  public static class FuelDetectionIOInputs {
    public int numTargets[] = new int[1];
    public Pose3d bestFuelPose = new Pose3d();
  }

  public void updateInputs(FuelDetectionIOInputs inputs);
}
