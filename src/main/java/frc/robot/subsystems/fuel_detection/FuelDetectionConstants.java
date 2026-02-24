package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

public class FuelDetectionConstants {
  private static final double CAMERA_HEIGHT_METERS = 0.5;

  public static final String LEFT_FUEL_CAMERA_NAME = "LeftFuelCamera";
  public static final String RIGHT_FUEL_CAMERA_NAME = "RightFuelCamera";

  /**
   * Transform from the robot's center to the left fuel-detecting camera.
   * This camera is 12 inches to the left and pointing 90 degrees to the left.
   */
  public static final Transform3d robotToLeftFuelCam =
      new Transform3d(
          new Translation3d(0, Units.inchesToMeters(12), CAMERA_HEIGHT_METERS),
          new Rotation3d(0, 0, Math.toRadians(90)));

  /**
   * Transform from the robot's center to the right fuel-detecting camera.
   * This camera is 12 inches to the right and pointing 90 degrees to the right.
   */
  public static final Transform3d robotToRightFuelCam =
      new Transform3d(
          new Translation3d(0, -Units.inchesToMeters(12), CAMERA_HEIGHT_METERS),
          new Rotation3d(0, 0, Math.toRadians(-90)));

  public static final String[] FUEL_CAMERA_NAMES =
      new String[] {LEFT_FUEL_CAMERA_NAME, RIGHT_FUEL_CAMERA_NAME};

  public static final Transform3d[] ROBOT_TO_FUEL_CAMERA_TRANSFORMS =
      new Transform3d[] {robotToLeftFuelCam, robotToRightFuelCam};
}
