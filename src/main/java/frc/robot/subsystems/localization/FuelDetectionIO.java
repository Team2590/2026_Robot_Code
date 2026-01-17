package frc.robot.subsystems.localization;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

public interface FuelDetectionIO {
  @AutoLog
  public static class FuelDetectionIOInputs {
    public double fuelYaws[] = new double[3];
    public Rotation2d fuelRotations[] = new Rotation2d[3];
    public Pose2d fuelPoses[] = new Pose2d[3];
    public int numTargets[] = new int[3];
  }

  public void updateInputs(FuelDetectionIOInputs inputs);
}