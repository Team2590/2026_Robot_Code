package frc.robot.subsystems.localization;

import static frc.robot.subsystems.localization.LocalizationConstants.*;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotState;
import frc.robot.subsystems.localization.LocalizationIO.LocalizationIOInputs;
import frc.robot.subsystems.localization.LocalizationIO.PoseObservationType;

import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;

public class Localization extends SubsystemBase {
  private final VisionConsumer consumer;
  private final LocalizationIOQuestNav questNavIO;
  private final LocalizationIO[] io;
  private final LocalizationIOInputsAutoLogged[] inputs;
  private final Pose3d[] tagPoseById;

  private boolean lastUpdateQuest = false;
  private boolean isQuestInvalid = false;
  // Current QuestNav standard deviations (switches between the two presets)
  private Matrix<N3, N1> currentQuestnavStdDevs = LocalizationConstants.QUESTNAV_STD_DEVS_HIGH;

  // Reusable std-devs matrix for per-observation corrections to avoid per-loop allocations
  private final Matrix<N3, N1> reusableStdDevs =
      VecBuilder.fill(0.0, 0.0, 0.0);


  private final List<Pose3d> allRobotPoses = new ArrayList<>();
  private Pose3d[] allRobotPosesBuffer = new Pose3d[0];

  @SuppressWarnings("unchecked")
  private final List<Pose3d>[] tagPosesByCamera;
  @SuppressWarnings("unchecked")
  private final List<Pose3d>[] robotPosesByCamera;
  @SuppressWarnings("unchecked")
  private final List<Pose3d>[] robotPosesAcceptedByCamera;
  @SuppressWarnings("unchecked")
  private final List<Pose3d>[] robotPosesRejectedByCamera;

  private final Pose3d[][] robotPosesBuffers;

  private final Timer periodicTimer = new Timer();
  private double periodicMinSeconds = Double.POSITIVE_INFINITY;
  private double periodicMaxSeconds = 0.0;
  private double periodicTotalSeconds = 0.0;
  private int periodicSamples = 0;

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

    int maxTagId = 0;
    for (AprilTag tag : aprilTagLayout.getTags()) {
      if (tag.ID > maxTagId) {
        maxTagId = tag.ID;
      }
    }
    this.tagPoseById = new Pose3d[maxTagId + 1];
    for (AprilTag tag : aprilTagLayout.getTags()) {
      if (tag.ID >= 0 && tag.ID < tagPoseById.length) {
        tagPoseById[tag.ID] = tag.pose;
      }
    }

    this.tagPosesByCamera = new ArrayList[inputs.length];
    this.robotPosesByCamera = new ArrayList[inputs.length];
    this.robotPosesAcceptedByCamera = new ArrayList[inputs.length];
    this.robotPosesRejectedByCamera = new ArrayList[inputs.length];
    this.robotPosesBuffers = new Pose3d[inputs.length][0];
    for (int i = 0; i < inputs.length; i++) {
      tagPosesByCamera[i] = new ArrayList<>();
      robotPosesByCamera[i] = new ArrayList<>();
      robotPosesAcceptedByCamera[i] = new ArrayList<>();
      robotPosesRejectedByCamera[i] = new ArrayList<>();
    }

    periodicTimer.start();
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
    periodicTimer.restart();

    if (questNavIO != null) {
      isQuestInvalid = questNavIO.isQuestInvalid();
    }

    boolean updateQuest = RobotState.getUpdateQuest();
    // Check if the match didn't start yet (i.e. robot disabed), then set the robot pose to new Pose2d()
    if (updateQuest != lastUpdateQuest) {
      lastUpdateQuest = updateQuest;
      // ENABLED: High trust in cameras (PhotonVision), low trust in QuestNav
      if (updateQuest) {
        currentQuestnavStdDevs = LocalizationConstants.QUESTNAV_STD_DEVS_HIGH;
        LocalizationConstants.cameraStdDevFactors = new double[] { 0.000015 };
      } else {
        // DISABLED: High trust in QuestNav (being force-fed odometry), low trust in cameras
        if (isQuestInvalid) {
          currentQuestnavStdDevs = LocalizationConstants.QUESTNAV_STD_DEVS_HIGH;
          LocalizationConstants.cameraStdDevFactors = new double[] { 0.000015 };
        } else {
          currentQuestnavStdDevs = LocalizationConstants.QUESTNAV_STD_DEVS_LOW;
          LocalizationConstants.cameraStdDevFactors = new double[] { 1000000 };
        }
      }
    }
    if (isQuestInvalid) {
      currentQuestnavStdDevs = LocalizationConstants.QUESTNAV_STD_DEVS_HIGH;
    }
    if (updateQuest && questNavIO != null && !isQuestInvalid) {
      Pose2d robotPose2d = RobotState.getDrive().getPose();
      Pose3d robotPose3d = new Pose3d(
        robotPose2d.getX(), robotPose2d.getY(), 0,
        new Rotation3d(0, 0, robotPose2d.getRotation().getRadians())
      );
      Pose3d questPose3d = robotPose3d.plus(LocalizationConstants.robotToQuest);
      questNavIO.resetPose(questPose3d);
    }
    Logger.recordOutput("Localization/updateQuest", updateQuest);
    Logger.recordOutput("Localization/isQuestInvalid", isQuestInvalid);

    // Initialize logging values
    allRobotPoses.clear();

    // Loop over cameras
    for (int cameraIndex = 0; cameraIndex < inputs.length; cameraIndex++) {
      io[cameraIndex].updateInputs(inputs[cameraIndex]);
      Logger.processInputs("Localization/Camera" + cameraIndex, inputs[cameraIndex]);

      // Initialize logging values
      List<Pose3d> tagPoses = tagPosesByCamera[cameraIndex];
      List<Pose3d> robotPoses = robotPosesByCamera[cameraIndex];
      List<Pose3d> robotPosesAccepted = robotPosesAcceptedByCamera[cameraIndex];
      List<Pose3d> robotPosesRejected = robotPosesRejectedByCamera[cameraIndex];
      tagPoses.clear();
      robotPoses.clear();
      robotPosesAccepted.clear();
      robotPosesRejected.clear();

      // Add tag poses
      for (int tagId : inputs[cameraIndex].tagIds) {
        if (tagId >= 0 && tagId < tagPoseById.length) {
          Pose3d tagPose = tagPoseById[tagId];
          if (tagPose != null) {
            tagPoses.add(tagPose);
          }
        }
      }
      Logger.recordOutput(
          "Localization/Camera" + cameraIndex + "TagIds", inputs[cameraIndex].tagIds);

      // Loop over pose observations
      for (var observation : inputs[cameraIndex].poseObservations) {
        // Check whether to reject pose
        boolean rejectPose = observation.tagCount() == 0 // Must have at least one tag
            || (observation.tagCount() == 1
                && observation.ambiguity() > maxAmbiguity) // Cannot be high ambiguity
            || Math.abs(observation.pose().getZ()) > maxZError // Must have realistic Z coordinate

            // Must be within the field boundaries
            || observation.pose().getX() < 0.0
            || observation.pose().getX() > aprilTagLayout.getFieldLength()
            || observation.pose().getY() < 0.0
            || observation.pose().getY() > aprilTagLayout.getFieldWidth()

            // Reject all QuestNav observations if the Quest is invalid
            || (observation.type() == PoseObservationType.QUESTNAV && isQuestInvalid);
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
          linearStdDev = currentQuestnavStdDevs.get(0, 0);
          angularStdDev = currentQuestnavStdDevs.get(2, 0);
        }

        // Send vision observation as correction
        if (questNavIO.isConnected()) {
          reusableStdDevs.set(0, 0, linearStdDev);
          reusableStdDevs.set(1, 0, linearStdDev);
          reusableStdDevs.set(2, 0, angularStdDev);
          consumer.accept(
              observation.pose().toPose2d(),
              observation.timestamp(),
              reusableStdDevs);
        }
      }

      // Log camera data
      Logger.recordOutput(
          "Localization/Camera" + Integer.toString(cameraIndex) + "/RobotPoses",
          copyToArray(robotPoses, cameraIndex));

      allRobotPoses.addAll(robotPoses);
    }

    double elapsed = periodicTimer.get();
    periodicMinSeconds = Math.min(periodicMinSeconds, elapsed);
    periodicMaxSeconds = Math.max(periodicMaxSeconds, elapsed);
    periodicTotalSeconds += elapsed;
    periodicSamples++;
    if (periodicSamples % 50 == 0) {
      double avg = periodicTotalSeconds / periodicSamples;
      Logger.recordOutput("Perf/LocalizationPeriodic/LastSeconds", elapsed);
      Logger.recordOutput("Perf/LocalizationPeriodic/MinSeconds", periodicMinSeconds);
      Logger.recordOutput("Perf/LocalizationPeriodic/MaxSeconds", periodicMaxSeconds);
      Logger.recordOutput("Perf/LocalizationPeriodic/AvgSeconds", avg);
    }
  }

  private Pose3d[] copyToArray(List<Pose3d> list, int cameraIndex) {
    Pose3d[] buffer = robotPosesBuffers[cameraIndex];
    int size = list.size();
    if (buffer.length != size) {
      buffer = new Pose3d[size];
      robotPosesBuffers[cameraIndex] = buffer;
    }
    for (int i = 0; i < size; i++) {
      buffer[i] = list.get(i);
    }
    return buffer;
  }

  private Pose3d[] copyAllRobotPoses() {
    int size = allRobotPoses.size();
    if (allRobotPosesBuffer.length != size) {
      allRobotPosesBuffer = new Pose3d[size];
    }
    for (int i = 0; i < size; i++) {
      allRobotPosesBuffer[i] = allRobotPoses.get(i);
    }
    return allRobotPosesBuffer;
  }

  @FunctionalInterface
  public static interface VisionConsumer {
    public void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }
}
