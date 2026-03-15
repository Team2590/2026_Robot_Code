package frc.robot.subsystems.localization;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import java.util.Set;

public class LocalizationConstants {
  // AprilTag layout
  public static AprilTagFieldLayout aprilTagLayout =
      AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

  public static final String PHOTON_TEST_CAMERA_NAME = "1mp_arducam_device_8";

  // Robot to camera transforms
  public static Transform3d robotToPhotonTestCamera =
      new Transform3d(
          Units.inchesToMeters(-7),
          Units.inchesToMeters(-12),
          Units.inchesToMeters(18.5),
          new Rotation3d(-Math.PI/2, Math.toRadians(0), -Math.PI/2));

  // Robot to quest transforms
  public static Transform3d robotToQuest =
      new Transform3d(
          Units.inchesToMeters(10.056),
          Units.inchesToMeters(8.938),
          0,
          new Rotation3d(0, 0, Units.degreesToRadians(70)));

  // Basic filtering thresholds
  public static double maxAmbiguity = 0.2;
  public static double maxZError = 0.75;

  // Standard deviation baselines, for 1 meter distance and 1 tag
  // (Adjusted automatically based on distance and # of tags)
  public static double linearStdDevBaseline = 0.1; // Meters // .02
  public static double angularStdDevBaseline = 0.06; // Radians

  // Standard deviation multipliers for each camera
  // (Adjust to trust some cameras more than others)
  public static double[] cameraStdDevFactors = new double[] {0.00001};

  // Multipliers to apply for MegaTag 2 observations
  public static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve
  public static double angularStdDevMegatag2Factor =
      Double.POSITIVE_INFINITY; // No rotation data available

  public static double DISTANCE_THRESHOLD = Units.inchesToMeters(120); // TODO: TUNE VALUE FOR COMP
  // QuestNav standard deviation presets
  public static final Matrix<N3, N1> QUESTNAV_STD_DEVS_HIGH =
      VecBuilder.fill(1000000, 1000000, 1000000);
  public static final Matrix<N3, N1> QUESTNAV_STD_DEVS_LOW =
      VecBuilder.fill(0.02, 0.02, 0.035);
}
