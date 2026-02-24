package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.FieldConstants;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.simulation.VisionTargetSim;
import org.photonvision.targeting.PhotonTrackedTarget;
import edu.wpi.first.wpilibj.Notifier;

/** Runnable that detects fuel pieces using PhotonVision sim. */
public class FuelDetectionRunnableSim implements Runnable {

  private final VisionSystemSim visionSim;
  private final Supplier<Pose2d> poseSupplier;
  private final List<PhotonCameraSim> cameraSims = new ArrayList<>();
  private final List<Transform3d> robotToCameraTransforms = new ArrayList<>();
  private final List<String> cameraNames = new ArrayList<>();
  private final Map<Integer, Pose3d> fuelTagMap = new HashMap<>(); // Map of ID to fuel pose
  private final List<VisionTargetSim> visionTargets = new ArrayList<>();

  private volatile Pose3d bestFuelPose = new Pose3d();
  private volatile Pose3d[] seenFuelPoses = new Pose3d[0];
  private volatile int numTargets = 0;

  private Notifier notifier;

  private static final int MIN_FUEL = 175;
  private static final int MAX_FUEL = 204;
  private static final double FUEL_HEIGHT = 0.05; // meters, small value above ground

  /** Sim constructor using default left/right camera constants. */
  public FuelDetectionRunnableSim(Supplier<Pose2d> poseSupplier) {
    this(
        FuelDetectionConstants.FUEL_CAMERA_NAMES,
        FuelDetectionConstants.ROBOT_TO_FUEL_CAMERA_TRANSFORMS,
        poseSupplier);
  }

  /** Sim constructor. */
  public FuelDetectionRunnableSim(
      String[] names, Transform3d[] robotToCameraTransforms, Supplier<Pose2d> poseSupplier) {
    this.poseSupplier = poseSupplier;
    visionSim = new VisionSystemSim("fuelDetection");

    // Generate random fuel poses and create a map for AprilTagFieldLayout
    Random random = new Random();
    int numFuel = random.nextInt(MAX_FUEL - MIN_FUEL + 1) + MIN_FUEL;
    int nextFuelTagId = 100;

    for (int i = 0; i < numFuel; i++) {
      double x = random.nextDouble() * FieldConstants.FIELD_LENGTH;
      double y = random.nextDouble() * FieldConstants.FIELD_WIDTH;
      Pose3d fuelPose = new Pose3d(x, y, FUEL_HEIGHT, new Rotation3d());
      fuelTagMap.put(nextFuelTagId, fuelPose);
      nextFuelTagId++;
    }

    // Create VisionTargetSim objects for processing
    for (Map.Entry<Integer, Pose3d> entry : fuelTagMap.entrySet()) {
      visionTargets.add(
          new VisionTargetSim(entry.getValue(), TargetModel.kAprilTag36h11, entry.getKey()));
    }

    // Add sim cameras for each camera config
    var cameraProperties = new SimCameraProperties();
    int count = Math.min(names.length, robotToCameraTransforms.length);
    for (int i = 0; i < count; i++) {
      PhotonCamera camera = new PhotonCamera(names[i]);
      PhotonCameraSim cameraSim = new PhotonCameraSim(camera, cameraProperties);
      visionSim.addCamera(cameraSim, robotToCameraTransforms[i]);
      cameraSims.add(cameraSim);
      this.robotToCameraTransforms.add(robotToCameraTransforms[i]);
      cameraNames.add(names[i]);
    }
  }

  public void startPeriodic(double periodSeconds) {
    if (notifier == null) {
      notifier = new Notifier(this);
      notifier.setName("FuelDetectionRunnableSim");
    }
    notifier.startPeriodic(periodSeconds);
  }

  @Override
  public void run() {
    // Clear previous outputs
    bestFuelPose = new Pose3d();
    seenFuelPoses = new Pose3d[0];
    numTargets = 0;

    Pose2d robotPose = poseSupplier != null ? poseSupplier.get() : null;
    if (robotPose == null) {
      logOutputs();
      return;
    }

    PhotonTrackedTarget bestOverallTarget = null;
    double minOverallDistanceSq = Double.MAX_VALUE;
    Set<Pose3d> uniqueSeenPoses = new HashSet<>();

    for (int i = 0; i < cameraSims.size(); i++) {
      PhotonCameraSim cameraSim = cameraSims.get(i);
      Transform3d robotToCamera = robotToCameraTransforms.get(i);
      Pose3d cameraPose = new Pose3d(robotPose).transformBy(robotToCamera);

      var result = cameraSim.process(0, cameraPose, visionTargets);
      int cameraTargets = 0;

      for (PhotonTrackedTarget target : result.getTargets()) {
        int fiducialId = target.getFiducialId();
        if (fuelTagMap.containsKey(fiducialId)) {
          Pose3d fuelPose = fuelTagMap.get(fiducialId);
          uniqueSeenPoses.add(fuelPose);
          cameraTargets++;

          double distanceSq =
              Math.pow(target.getBestCameraToTarget().getTranslation().getNorm(), 2);
          if (distanceSq < minOverallDistanceSq) {
            minOverallDistanceSq = distanceSq;
            bestOverallTarget = target;
          }
        }
      }

      Logger.recordOutput("FuelDetection/" + cameraNames.get(i) + "/NumTargets", cameraTargets);
    }

    seenFuelPoses = uniqueSeenPoses.toArray(new Pose3d[0]);
    numTargets = seenFuelPoses.length;
    if (bestOverallTarget != null) {
      bestFuelPose = fuelTagMap.get(bestOverallTarget.getFiducialId());
    }
    logOutputs();
  }

  private void logOutputs() {
    Logger.recordOutput("FuelDetection/TotalUniqueFuels", numTargets);
    Logger.recordOutput("FuelDetection/SeenFuelPoses", seenFuelPoses);
    if (bestFuelPose != null && !bestFuelPose.equals(new Pose3d())) {
      Logger.recordOutput("FuelDetection/BestFuelPose", bestFuelPose);
    }
  }

  public Pose3d getBestFuelPose() {
    return bestFuelPose;
  }

  public Pose3d[] getSeenFuelPoses() {
    return seenFuelPoses;
  }

  public int getNumTargets() {
    return numTargets;
  }
}
