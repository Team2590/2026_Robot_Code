package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.FieldConstants;
import frc.robot.subsystems.localization.LocalizationIOPhotonVision; // For CameraConfig
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.Set;
import java.util.function.Supplier;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.simulation.VisionTargetSim;
import org.photonvision.estimation.TargetModel;
import org.photonvision.targeting.PhotonTrackedTarget;

public class FuelDetectionIOPhotonVisionSim implements FuelDetectionIO {

  private final VisionSystemSim visionSim;
  private final Supplier<Pose2d> poseSupplier;
  private final List<PhotonCameraSim> cameraSims = new ArrayList<>();
  private final Map<Integer, Pose3d> fuelTagMap = new HashMap<>(); // Map of ID to actual fuel pose
  private final List<Transform3d> robotToCameraTransforms = new ArrayList<>();
  private final List<VisionTargetSim> visionTargets = new ArrayList<>();

  private static final int MIN_FUEL = 175;
  private static final int MAX_FUEL = 204;
  private static final double FUEL_HEIGHT = 0.05; // meters, assuming fuel is on the ground, small value

  /**
   * Creates a new FuelDetectionIOPhotonVisionSim.
   *
   * @param cameraConfigs List of camera configurations (name and robotToCamera transform).
   * @param poseSupplier Supplier for the robot pose to use in simulation.
   */
  public FuelDetectionIOPhotonVisionSim(
      List<LocalizationIOPhotonVision.CameraConfig> cameraConfigs, Supplier<Pose2d> poseSupplier) {
    this.poseSupplier = poseSupplier;
    visionSim = new VisionSystemSim("fuelDetection");

    // Generate random fuel poses and create a map for AprilTagFieldLayout
    Random random = new Random();
    int numFuel = random.nextInt(MAX_FUEL - MIN_FUEL + 1) + MIN_FUEL;
    // Starting tag IDs from a high number to avoid conflict with official AprilTags
    int nextFuelTagId = 100;

    for (int i = 0; i < numFuel; i++) {
      double x = random.nextDouble() * FieldConstants.FIELD_LENGTH;
      double y = random.nextDouble() * FieldConstants.FIELD_WIDTH;
      Pose3d fuelPose = new Pose3d(x, y, FUEL_HEIGHT, new Rotation3d());
      fuelTagMap.put(nextFuelTagId, fuelPose);
      nextFuelTagId++;
    }

    // Create a list of VisionTargetSim objects for processing
    for (Map.Entry<Integer, Pose3d> entry : fuelTagMap.entrySet()) {
      visionTargets.add(
          new VisionTargetSim(entry.getValue(), TargetModel.kAprilTag36h11, entry.getKey()));
    }

    // Add sim cameras for each camera config
    var cameraProperties = new SimCameraProperties();
    for (LocalizationIOPhotonVision.CameraConfig config : cameraConfigs) {
      PhotonCamera camera = new PhotonCamera(config.name());
      PhotonCameraSim cameraSim = new PhotonCameraSim(camera, cameraProperties);
      visionSim.addCamera(cameraSim, config.robotToCamera());
      cameraSims.add(cameraSim);
      robotToCameraTransforms.add(config.robotToCamera());
    }
  }

  @Override
  public void updateInputs(FuelDetectionIOInputs inputs) {
    // Clear previous inputs
    inputs.seenFuelPoses = new Pose3d[0];
    inputs.numTargets = new int[] {0};
    inputs.bestFuelPose = new Pose3d();

    Pose2d robotPose = poseSupplier.get();
    if (robotPose == null) {
      return;
    }

    PhotonTrackedTarget bestOverallTarget = null;
    double minOverallDistanceSq = Double.MAX_VALUE;
    Set<Pose3d> uniqueSeenPoses = new HashSet<>();

    // Manually process each camera
    for (int i = 0; i < cameraSims.size(); i++) {
      PhotonCameraSim cameraSim = cameraSims.get(i);
      Transform3d robotToCamera = robotToCameraTransforms.get(i);
      Pose3d cameraPose = new Pose3d(robotPose).transformBy(robotToCamera);

      // Process a frame from this camera
      var result = cameraSim.process(0, cameraPose, visionTargets);

      // Find the best target from this camera's result and populate seen fuel poses
      for (PhotonTrackedTarget target : result.getTargets()) {
        int fiducialId = target.getFiducialId();
        if (fuelTagMap.containsKey(fiducialId)) {
          Pose3d fuelPose = fuelTagMap.get(fiducialId);
          uniqueSeenPoses.add(fuelPose);

          double distanceSq = Math.pow(target.getBestCameraToTarget().getTranslation().getNorm(),2);
          if (distanceSq < minOverallDistanceSq) {
            minOverallDistanceSq = distanceSq;
            bestOverallTarget = target;
          }
        }
      }
    }

    // Update inputs with aggregated results
    inputs.seenFuelPoses = uniqueSeenPoses.toArray(new Pose3d[0]);
    inputs.numTargets = new int[] {uniqueSeenPoses.size()};
    if (bestOverallTarget != null) {
      inputs.bestFuelPose = fuelTagMap.get(bestOverallTarget.getFiducialId());
    }
  }
}
