package frc.robot.subsystems.localization;

import static frc.robot.subsystems.localization.LocalizationConstants.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotState;
import frc.robot.subsystems.localization.LocalizationIO.PoseObservationType;
import frc.robot.subsystems.localization.LocalizationIO.LocalizationIOInputs;

import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;

public class Localization extends SubsystemBase {
  private final VisionConsumer consumer;
  private final LocalizationIOQuestNav questNavIO;
  private final LocalizationIO[] io;
  private final LocalizationIOInputsAutoLogged[] inputs;

  // Phase 1 Optimization: Reuse collections instead of allocating every cycle
  private final List<Pose3d> allTagPoses = new ArrayList<>();
  private final List<Pose3d> allRobotPoses = new ArrayList<>();
  private final List<Pose3d> allRobotPosesAccepted = new ArrayList<>();
  private final List<Pose3d> allRobotPosesRejected = new ArrayList<>();
  
  // Per-camera collections (reused each cycle)
  private final List<Pose3d>[] tagPosesPerCamera;
  private final List<Pose3d>[] robotPosesPerCamera;
  private final List<Pose3d>[] robotPosesAcceptedPerCamera;
  private final List<Pose3d>[] robotPosesRejectedPerCamera;

  // Phase 1 Optimization: Cache constants state to avoid unnecessary updates
  private boolean lastUpdateQuestState = false;
  
  // Phase 1 Optimization: Track if QuestNav has been reset in current disable period
  private boolean questNavResetThisPeriod = false;

  // Phase 1 Optimization: Cache field dimensions to avoid repeated method calls
  private final double fieldLength;
  private final double fieldWidth;

  // Phase 2 Optimization: Pre-compute log keys to avoid string concatenation in hot loop
  private static final String UPDATE_QUEST_KEY = "Localization/updateQuest";
  private static final String SUMMARY_ROBOT_POSES_KEY = "Localization/Summary/RobotPoses";
  private final String[] cameraLogKeys;
  private final String[] cameraTagIdKeys;
  private final String[] cameraRobotPoseKeys;

  public Localization(VisionConsumer consumer, LocalizationIOQuestNav questNavIO, LocalizationIO... cameraIOs) {
    this.consumer = consumer;
    this.questNavIO = questNavIO;

    // Create a new array to hold all VisionIO objects
    this.io = new LocalizationIO[cameraIOs.length + (questNavIO != null ? 1 : 0)];
    int ioIndex = 0;

    // Add camera IOs to the array
    for (LocalizationIO cameraIO : cameraIOs) {
      this.io[ioIndex++] = cameraIO;
    }

    // Add questNavIO to the array if it exists
    if (questNavIO != null) {
      this.io[ioIndex] = questNavIO;
    }

    // Initialize inputs
    this.inputs = new LocalizationIOInputsAutoLogged[io.length];
    for (int i = 0; i < inputs.length; i++) {
      inputs[i] = new LocalizationIOInputsAutoLogged();
    }

    // Phase 1 Optimization: Initialize per-camera collections
    @SuppressWarnings("unchecked")
    List<Pose3d>[] tempTagPoses = new List[io.length];
    @SuppressWarnings("unchecked")
    List<Pose3d>[] tempRobotPoses = new List[io.length];
    @SuppressWarnings("unchecked")
    List<Pose3d>[] tempRobotPosesAccepted = new List[io.length];
    @SuppressWarnings("unchecked")
    List<Pose3d>[] tempRobotPosesRejected = new List[io.length];
    
    for (int i = 0; i < io.length; i++) {
      tempTagPoses[i] = new ArrayList<>();
      tempRobotPoses[i] = new ArrayList<>();
      tempRobotPosesAccepted[i] = new ArrayList<>();
      tempRobotPosesRejected[i] = new ArrayList<>();
    }
    
    this.tagPosesPerCamera = tempTagPoses;
    this.robotPosesPerCamera = tempRobotPoses;
    this.robotPosesAcceptedPerCamera = tempRobotPosesAccepted;
    this.robotPosesRejectedPerCamera = tempRobotPosesRejected;

    // Phase 1 Optimization: Cache field dimensions
    this.fieldLength = aprilTagLayout.getFieldLength();
    this.fieldWidth = aprilTagLayout.getFieldWidth();

    // Phase 2 Optimization: Pre-compute log keys to avoid string concatenation in hot loop
    this.cameraLogKeys = new String[io.length];
    this.cameraTagIdKeys = new String[io.length];
    this.cameraRobotPoseKeys = new String[io.length];
    for (int i = 0; i < io.length; i++) {
      cameraLogKeys[i] = "Localization/Camera" + i;
      cameraTagIdKeys[i] = "Localization/Camera" + i + "TagIds";
      cameraRobotPoseKeys[i] = "Localization/Camera" + i + "/RobotPoses";
    }
  }

  public void resetQuestPose() {
    questNavIO.resetPose();
  }

  public void setQuestPose(Pose3d pose) {
    questNavIO.resetPose(pose);
  }

  public LocalizationIOQuestNav getQuestNavIO() {
    return questNavIO;
  }

  public Localization(VisionConsumer consumer, LocalizationIO... io) {
    this(consumer, null, io);
  }

  @Override
  public void periodic() {
    boolean updateQuest = DriverStation.isDSAttached() && DriverStation.isDisabled();
    
    // Phase 1 Optimization: Only update constants when state actually changes
    if (updateQuest != lastUpdateQuestState) {
      if (updateQuest) {
        // ENABLED: High trust in cameras (PhotonVision), low trust in QuestNav
        LocalizationConstants.QUESTNAV_STD_DEVS = VecBuilder.fill(1000000, 1000000, 1000000);
        LocalizationConstants.cameraStdDevFactors = new double[] { 0.000015 };
        // Reset flag when entering disabled state
        questNavResetThisPeriod = false;
      } else {
        // DISABLED: High trust in QuestNav (being force-fed odometry), low trust in cameras
        LocalizationConstants.QUESTNAV_STD_DEVS = VecBuilder.fill(0.02, 0.02, 0.035);
        LocalizationConstants.cameraStdDevFactors = new double[] { 1000000 };
        // Reset flag when leaving disabled state
        questNavResetThisPeriod = false;
      }
      lastUpdateQuestState = updateQuest;
    }
    
    // Phase 1 Optimization: Only reset QuestNav pose once per disable period
    if (updateQuest && questNavIO != null && !questNavResetThisPeriod) {
      Pose2d robotPose2d = RobotState.getDrive().getPose();
      Pose3d robotPose3d = new Pose3d(
        robotPose2d.getX(), robotPose2d.getY(), 0,
        new Rotation3d(0, 0, robotPose2d.getRotation().getRadians())
      );
      Pose3d questPose3d = robotPose3d.plus(LocalizationConstants.robotToQuest);
      questNavIO.resetPose(questPose3d);
      questNavResetThisPeriod = true;
    }
    
    Logger.recordOutput(UPDATE_QUEST_KEY, updateQuest);

    // Phase 1 Optimization: Clear and reuse collections instead of allocating new ones
    allTagPoses.clear();
    allRobotPoses.clear();
    allRobotPosesAccepted.clear();
    allRobotPosesRejected.clear();

    double minStdDevFactor = Double.MAX_VALUE;

    // Loop over cameras
    for (int cameraIndex = 0; cameraIndex < inputs.length; cameraIndex++) {
      io[cameraIndex].updateInputs(inputs[cameraIndex]);
      Logger.processInputs(cameraLogKeys[cameraIndex], inputs[cameraIndex]);

      // Phase 1 Optimization: Clear and reuse per-camera collections
      List<Pose3d> tagPoses = tagPosesPerCamera[cameraIndex];
      List<Pose3d> robotPoses = robotPosesPerCamera[cameraIndex];
      List<Pose3d> robotPosesAccepted = robotPosesAcceptedPerCamera[cameraIndex];
      List<Pose3d> robotPosesRejected = robotPosesRejectedPerCamera[cameraIndex];
      
      tagPoses.clear();
      robotPoses.clear();
      robotPosesAccepted.clear();
      robotPosesRejected.clear();

      // Add tag poses
      for (int tagId : inputs[cameraIndex].tagIds) {
        var tagPose = aprilTagLayout.getTagPose(tagId);
        if (tagPose.isPresent()) {
          tagPoses.add(tagPose.get());
        }
      }
      Logger.recordOutput(cameraTagIdKeys[cameraIndex], inputs[cameraIndex].tagIds);

      // Loop over pose observations
      for (var observation : inputs[cameraIndex].poseObservations) {
        // Check whether to reject pose
        boolean rejectPose = observation.tagCount() == 0 // Must have at least one tag
            || (observation.tagCount() == 1
                && observation.ambiguity() > maxAmbiguity) // Cannot be high ambiguity
            || Math.abs(observation.pose().getZ()) > maxZError // Must have realistic Z coordinate

            // Must be within the field boundaries
            // Phase 1 Optimization: Use cached field dimensions instead of method calls
            || observation.pose().getX() < 0.0
            || observation.pose().getX() > fieldLength
            || observation.pose().getY() < 0.0
            || observation.pose().getY() > fieldWidth;
        // Add pose to log
        robotPoses.add(observation.pose());
        if (rejectPose) {
          robotPosesRejected.add(observation.pose());
        } else {
          robotPosesAccepted.add(observation.pose());
        }

        // Skip if rejected
        if (rejectPose) {
          continue;
        }

        // For other vision observations (e.g., PhotonVision), calculate standard
        // deviations and
        // send as corrections
        double stdDevFactor = Math.pow(observation.averageTagDistance(), 2.0) / observation.tagCount();
        if (observation.type() != PoseObservationType.QUESTNAV && stdDevFactor < minStdDevFactor) {
          minStdDevFactor = stdDevFactor;
        }
        double linearStdDev = linearStdDevBaseline * stdDevFactor;
        double angularStdDev = angularStdDevBaseline * stdDevFactor;
        if (observation.type() == PoseObservationType.MEGATAG_2) {
          linearStdDev *= linearStdDevMegatag2Factor;
          angularStdDev *= angularStdDevMegatag2Factor;
        } else if (cameraIndex < cameraStdDevFactors.length) {
          linearStdDev *= cameraStdDevFactors[cameraIndex];
          angularStdDev *= cameraStdDevFactors[cameraIndex];
        }

        if (observation.type() == PoseObservationType.QUESTNAV) {
          linearStdDev = LocalizationConstants.QUESTNAV_STD_DEVS.get(0, 0);
          angularStdDev = LocalizationConstants.QUESTNAV_STD_DEVS.get(2, 0);
        }

        // Send vision observation as correction
        consumer.accept(
            observation.pose().toPose2d(),
            observation.timestamp(),
            VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
      }

      // Log camera data
      Logger.recordOutput(
          cameraRobotPoseKeys[cameraIndex],
          robotPoses.toArray(new Pose3d[robotPoses.size()]));

      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
    }

    // Log summary data
    Logger.recordOutput(
        SUMMARY_ROBOT_POSES_KEY, allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
  }

  @FunctionalInterface
  public static interface VisionConsumer {
    public void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }
}
