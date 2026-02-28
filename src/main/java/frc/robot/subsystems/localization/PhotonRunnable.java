package frc.robot.subsystems.localization;

import static frc.robot.PhysicalConstants.FIELD_LENGTH;
import static frc.robot.PhysicalConstants.FIELD_WIDTH;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFieldLayout.OriginPosition;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Matrix;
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
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonPipelineResult;

/** Runnable that gets AprilTag data from PhotonVision. */
public class PhotonRunnable implements Runnable {

  private final PhotonPoseEstimator photonPoseEstimator;
  private final PhotonCamera photonCamera;
  private final AtomicReference<EstimatedRobotPose> atomicEstimatedRobotPose =
      new AtomicReference<EstimatedRobotPose>();
  public final ArrayList<TimestampedVisionUpdate> updates =
      new ArrayList<TimestampedVisionUpdate>();
  private Pose3d RobotPose = new Pose3d(0, 0, 0, new Rotation3d(0, 0, 0));
  private static PhotonPipelineResult photonResults;
  private Transform3d cameraTransform;
  public final AprilTagFieldLayout layout;
  private double APRILTAG_AMBIGUITY_THRESHOLD = 0.2;
  private final String cameraName;
  private static final Matrix<N3, N1> QUEST_STD_DEVS =
      VecBuilder.fill(0.000015, 0.000015, 0.000015);
  private static final Matrix<N3, N1> NO_VISION_STD_DEVS =
      VecBuilder.fill(1000000, 1000000, 1000000);
  private Matrix<N3, N1> latestStdDevs = QUEST_STD_DEVS;
  private final int[] NO_TAGS_IN_SIGHT = new int[0];

  public PhotonRunnable(String name, Transform3d cameraTransform3d) {
    this.cameraName = name;
    this.photonCamera = new PhotonCamera(name);
    this.cameraTransform = cameraTransform3d;
    PhotonPoseEstimator photonPoseEstimator = null;
    layout = AprilTagFields.kDefaultField.loadAprilTagLayoutField();
    // PV estimates will always be blue, they'll get flipped by robot thread
    layout.setOrigin(OriginPosition.kBlueAllianceWallRightSide);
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
    // Get AprilTag data
    if (photonPoseEstimator != null && photonCamera != null) {
      photonResults = photonCamera.getLatestResult();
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
                      addVisionUpdate(estimatedRobotPose);
                    }
                  });
        }
      } else {
        // Logger.recordOutput("Localization/" + cameraName + "/Tags In Sight", NO_TAGS_IN_SIGHT);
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
      return QUEST_STD_DEVS;
    }
    return NO_VISION_STD_DEVS;
  }

  public Matrix<N3, N1> getLatestStdDevs() {
    return latestStdDevs;
  }

  private void addVisionUpdate(EstimatedRobotPose estimatedRobotPose) {
    latestStdDevs = getCurrentStdDevs();
    TimestampedVisionUpdate update =
        new TimestampedVisionUpdate(
            estimatedRobotPose.timestampSeconds,
            estimatedRobotPose.estimatedPose.toPose2d(),
            latestStdDevs);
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
