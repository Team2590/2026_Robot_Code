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

  public static final String[] PHOTON_CAMERA_NAMES =
      new String[] {PHOTON_TEST_CAMERA_NAME};

  public static final Transform3d[] ROBOT_TO_PHOTON_CAMERA_TRANSFORMS =
      new Transform3d[] {robotToPhotonTestCamera};

  // Robot to quest transforms
  public static Transform3d robotToQuest =
      new Transform3d(
          0.31,
          0,
          0,
          new Rotation3d(0, 0, 0));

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

  public static Matrix<N3, N1> QUESTNAV_STD_DEVS = VecBuilder.fill(1000000, 1000000, 1000000);
}
