package frc.robot.subsystems.localization;

import static frc.robot.PhysicalConstants.FIELD_LENGTH;
import static frc.robot.PhysicalConstants.FIELD_WIDTH;
import static frc.robot.subsystems.localization.LocalizationConstants.aprilTagLayout;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.RobotContainer;
import frc.robot.util.PoseEstimator.TimestampedVisionUpdate;
import java.util.ArrayList;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Supplier;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;

/** Runnable that gets AprilTag data from PhotonVision sim. */
public class PhotonRunnableSim implements Runnable {

  private static VisionSystemSim visionSim;

  private final Supplier<Pose2d> poseSupplier;
  private final PhotonPoseEstimator photonPoseEstimator;
  private final PhotonCamera photonCamera;
  private final AtomicReference<EstimatedRobotPose> atomicEstimatedRobotPose =
      new AtomicReference<EstimatedRobotPose>();
  public final ArrayList<TimestampedVisionUpdate> updates =
      new ArrayList<TimestampedVisionUpdate>();
  private static Pose3d RobotPose = new Pose3d(0, 0, 0, new Rotation3d(0, 0, 0));
  private static PhotonPipelineResult photonResults;
  private Transform3d cameraTransform;
  public final edu.wpi.first.apriltag.AprilTagFieldLayout layout;
  private double APRILTAG_AMBIGUITY_THRESHOLD = 0.2;
  private final String cameraName;
  private Matrix<N3, N1> latestStdDevs = VecBuilder.fill(0.000015, 0.000015, 0.000015);

  public PhotonRunnableSim(
      String name, Transform3d cameraTransform3d, Supplier<Pose2d> poseSupplier) {
    this.cameraName = name;
    this.photonCamera = new PhotonCamera(name);
    this.cameraTransform = cameraTransform3d;
    this.poseSupplier = poseSupplier;

    // Initialize vision sim once
    if (visionSim == null) {
      visionSim = new VisionSystemSim("main");
      visionSim.addAprilTags(aprilTagLayout);
    }

    // Add sim camera
    var cameraProperties = new SimCameraProperties();
    PhotonCameraSim cameraSim = new PhotonCameraSim(photonCamera, cameraProperties);
    visionSim.addCamera(cameraSim, cameraTransform3d);

    PhotonPoseEstimator photonPoseEstimator = null;
    layout = aprilTagLayout;
    if (photonCamera != null) {
      photonPoseEstimator =
          new PhotonPoseEstimator(
              layout, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, cameraTransform3d);
      photonPoseEstimator.setMultiTagFallbackStrategy(PoseStrategy.LOWEST_AMBIGUITY);
    }
    this.photonPoseEstimator = photonPoseEstimator;
  }

  @Override
  public void run() {
    // Update sim vision from current robot pose
    if (poseSupplier != null) {
      Pose2d pose = poseSupplier.get();
      if (pose != null) {
        visionSim.update(pose);
      }
    }

    // Get AprilTag data
    if (photonPoseEstimator != null && photonCamera != null) {
      photonResults = photonCamera.getLatestResult();
      var timestamp = photonResults.getTimestampSeconds();
      if (photonResults.hasTargets()) {
        // Logger.recordOutput(
        //     "Localization/" + cameraName + "/Tags In Sight", getTagIds(photonResults));
        if (photonResults.targets.size() > 1
            || photonResults.targets.get(0).getPoseAmbiguity() < APRILTAG_AMBIGUITY_THRESHOLD) {
          photonPoseEstimator
              .update(photonResults)
              .ifPresent(
                  estimatedRobotPose -> {
                    RobotPose = estimatedRobotPose.estimatedPose;
                    var estimatedPose = estimatedRobotPose.estimatedPose;
                    // Logger.recordOutput("Localization/" + cameraName + "/Robot Pose", estimatedPose);
                    // Make sure the measurement is on the field
                    if (estimatedPose.getX() > 0.0
                        && estimatedPose.getX() <= FIELD_LENGTH
                        && estimatedPose.getY() > 0.0
                        && estimatedPose.getY() <= FIELD_WIDTH) {
                      atomicEstimatedRobotPose.set(estimatedRobotPose);
                      addVisionUpdate(estimatedRobotPose, timestamp);
                    }
                  });
        }
      } else {
        // Logger.recordOutput("Localization/" + cameraName + "/Tags In Sight", new int[] {});
      }
    }
  }

  public Pose3d getRobotPose3d() {
    return RobotPose;
  }

  public Pose2d getRobotPose2d() {
    return RobotPose.toPose2d();
  }

  /**
   * Gets the latest robot pose. Calling this will only return the pose once. If it returns a
   * non-null value, it is a new estimate that hasn't been returned before. This pose will always be
   * for the BLUE alliance. It must be flipped if the current alliance is RED.
   *
   * @return latest estimated pose
   */
  public EstimatedRobotPose grabLatestEstimatedPose() {
    return atomicEstimatedRobotPose.getAndSet(null);
  }

  public TimestampedVisionUpdate getPoseAtTimestamp(double timestamp) {
    var estimated = grabLatestEstimatedPose();
    if (estimated == null) {
      return null;
    }
    latestStdDevs = getCurrentStdDevs();
    return new TimestampedVisionUpdate(timestamp, estimated.estimatedPose.toPose2d(), latestStdDevs);
  }

  public TimestampedVisionUpdate grabLatestVisionUpdate() {
    synchronized (updates) {
      if (updates.isEmpty()) {
        return null;
      }
      TimestampedVisionUpdate latest = updates.get(updates.size() - 1);
      updates.clear();
      return latest;
    }
  }

  private Matrix<N3, N1> getCurrentStdDevs() {
    boolean usePhoton = DriverStation.isDisabled();
    if (usePhoton) {
      return VecBuilder.fill(0.000015, 0.000015, 0.000015);
    }
    return VecBuilder.fill(1000000, 1000000, 1000000);
  }

  public Matrix<N3, N1> getLatestStdDevs() {
    return latestStdDevs;
  }

  private void addVisionUpdate(EstimatedRobotPose estimatedRobotPose, double timestamp) {
    latestStdDevs = getCurrentStdDevs();
    TimestampedVisionUpdate update =
        new TimestampedVisionUpdate(
            timestamp, estimatedRobotPose.estimatedPose.toPose2d(), latestStdDevs);
    synchronized (updates) {
      updates.clear();
      updates.add(update);
      if (RobotContainer.poseEstimator != null) {
        RobotContainer.poseEstimator.addVisionData(updates);
      }
      updates.clear();
    }
  }

  private int[] getTagIds(PhotonPipelineResult results) {
    int targetCount = results.targets.size();
    int[] ids = new int[targetCount];
    for (int i = 0; i < targetCount; i++) {
      ids[i] = results.targets.get(i).getFiducialId();
    }
    return ids;
  }
}
