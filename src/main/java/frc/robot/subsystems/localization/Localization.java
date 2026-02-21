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

import java.util.LinkedList;
import java.util.List;
import org.littletonrobotics.junction.Logger;

public class Localization extends SubsystemBase {
  private final VisionConsumer consumer;
  private final LocalizationIOQuestNav questNavIO;
  private final LocalizationIO[] io;
  private final LocalizationIOInputsAutoLogged[] inputs;

  // Reusable lists to avoid allocations every cycle
  private final List<Pose3d> allTagPoses = new LinkedList<>();
  private final List<Pose3d> allRobotPoses = new LinkedList<>();
  private final List<Pose3d> allRobotPosesAccepted = new LinkedList<>();
  private final List<Pose3d> allRobotPosesRejected = new LinkedList<>();
  private final List<Pose3d> tagPoses = new LinkedList<>();
  private final List<Pose3d> robotPoses = new LinkedList<>();
  private final List<Pose3d> robotPosesAccepted = new LinkedList<>();
  private final List<Pose3d> robotPosesRejected = new LinkedList<>();

  // Cache field boundaries to avoid repeated lookups
  private final double fieldLength;
  private final double fieldWidth;

  // Note: Matrix is immutable, so we can't reuse it, but VecBuilder.fill() is already optimized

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

    // Cache field boundaries
    this.fieldLength = aprilTagLayout.getFieldLength();
    this.fieldWidth = aprilTagLayout.getFieldWidth();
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
    // Check if the match didn't start yet (i.e. robot disabed), then set the robot pose to new Pose2d()
    if (updateQuest) {
      // ENABLED: High trust in cameras (PhotonVision), low trust in QuestNav
      LocalizationConstants.QUESTNAV_STD_DEVS = VecBuilder.fill(1000000, 1000000, 1000000);
      LocalizationConstants.cameraStdDevFactors = new double[] { 0.000015 };
      if (questNavIO != null) {
        // Cache pose to avoid potential circular dependency issues
        Pose2d robotPose2d = RobotState.getDrive().getPose();
        Pose3d robotPose3d = new Pose3d(
          robotPose2d.getX(), robotPose2d.getY(), 0,
          new Rotation3d(0, 0, robotPose2d.getRotation().getRadians())
        );
        Pose3d questPose3d = robotPose3d.plus(LocalizationConstants.robotToQuest);
        questNavIO.resetPose(questPose3d);
      }
    } else {
      // DISABLED: High trust in QuestNav (being force-fed odometry), low trust in cameras
      LocalizationConstants.QUESTNAV_STD_DEVS = VecBuilder.fill(0.02, 0.02, 0.035);
      LocalizationConstants.cameraStdDevFactors = new double[] { 1000000 };
    }
    Logger.recordOutput("Localization/updateQuest", updateQuest);

    // Clear reusable lists (faster than creating new ones)
    allTagPoses.clear();
    allRobotPoses.clear();
    allRobotPosesAccepted.clear();
    allRobotPosesRejected.clear();

    double minStdDevFactor = Double.MAX_VALUE;

    // Loop over cameras
    for (int cameraIndex = 0; cameraIndex < inputs.length; cameraIndex++) {
      io[cameraIndex].updateInputs(inputs[cameraIndex]);
      Logger.processInputs("Localization/Camera" + cameraIndex, inputs[cameraIndex]);

      // Early exit if no observations to process
      if (inputs[cameraIndex].poseObservations.length == 0) {
        continue;
      }

      // Clear reusable lists for this camera
      tagPoses.clear();
      robotPoses.clear();
      robotPosesAccepted.clear();
      robotPosesRejected.clear();

      // Add tag poses (only if there are tag IDs to avoid unnecessary work)
      int[] tagIds = inputs[cameraIndex].tagIds;
      if (tagIds.length > 0) {
        for (int tagId : tagIds) {
          var tagPose = aprilTagLayout.getTagPose(tagId);
          if (tagPose.isPresent()) {
            tagPoses.add(tagPose.get());
          }
        }
      }
      Logger.recordOutput(
          "Localization/Camera" + cameraIndex + "TagIds", tagIds);

      // Loop over pose observations
      for (var observation : inputs[cameraIndex].poseObservations) {
        // Cache pose and values to avoid repeated method calls
        Pose3d observationPose = observation.pose();
        double poseX = observationPose.getX();
        double poseY = observationPose.getY();
        double poseZ = observationPose.getZ();
        int tagCount = observation.tagCount();

        // Check whether to reject pose (use cached values and field boundaries)
        boolean rejectPose = tagCount == 0 // Must have at least one tag
            || (tagCount == 1 && observation.ambiguity() > maxAmbiguity) // Cannot be high ambiguity
            || Math.abs(poseZ) > maxZError // Must have realistic Z coordinate
            || poseX < 0.0 || poseX > fieldLength // Must be within field boundaries (use cached)
            || poseY < 0.0 || poseY > fieldWidth;

        // Add pose to log
        robotPoses.add(observationPose);
        if (rejectPose) {
          robotPosesRejected.add(observationPose);
          continue; // Skip processing if rejected
        }

        robotPosesAccepted.add(observationPose);

        // Calculate standard deviations and send as corrections
        double linearStdDev;
        double angularStdDev;

        if (observation.type() == PoseObservationType.QUESTNAV) {
          linearStdDev = LocalizationConstants.QUESTNAV_STD_DEVS.get(0, 0);
          angularStdDev = LocalizationConstants.QUESTNAV_STD_DEVS.get(2, 0);
        } else {
          // Use multiplication instead of Math.pow for better performance (x^2 = x*x)
          double avgDistance = observation.averageTagDistance();
          double stdDevFactor = (avgDistance * avgDistance) / tagCount;
          if (stdDevFactor < minStdDevFactor) {
            minStdDevFactor = stdDevFactor;
          }
          linearStdDev = linearStdDevBaseline * stdDevFactor;
          angularStdDev = angularStdDevBaseline * stdDevFactor;

          if (observation.type() == PoseObservationType.MEGATAG_2) {
            linearStdDev *= linearStdDevMegatag2Factor;
            angularStdDev *= angularStdDevMegatag2Factor;
          } else if (cameraIndex < cameraStdDevFactors.length) {
            linearStdDev *= cameraStdDevFactors[cameraIndex];
            angularStdDev *= cameraStdDevFactors[cameraIndex];
          }
        }

        // Send vision observation as correction
        consumer.accept(
            observationPose.toPose2d(),
            observation.timestamp(),
            VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
      }

      // Log camera data (only if there are poses to avoid unnecessary array creation)
      if (!robotPoses.isEmpty()) {
        Logger.recordOutput(
            "Localization/Camera" + cameraIndex + "/RobotPoses",
            robotPoses.toArray(new Pose3d[robotPoses.size()]));
      }

      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
    }

    // Log summary data (only if there are poses)
    if (!allRobotPoses.isEmpty()) {
      Logger.recordOutput(
          "Localization/Summary/RobotPoses", allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
    }
  }

  @FunctionalInterface
  public static interface VisionConsumer {
    public void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }
}
