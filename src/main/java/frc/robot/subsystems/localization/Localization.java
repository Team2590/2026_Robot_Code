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
  // private boolean wasDisabled = true;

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
        Pose2d robotPose2d = RobotState.getDrive().getPose();
        Pose3d robotPose3d = new Pose3d(
          robotPose2d.getX(), robotPose2d.getY(), 0,
          new Rotation3d(0, 0, robotPose2d.getRotation().getRadians())
        );
        // Pose2d questPose2d = questNavIO.questPose;
        // Pose3d questPose3d = new Pose3d(
        //   questPose2d.getX(), questPose2d.getY(), 0, new Rotation3d(0,0,questPose2d.getRotation().getRadians())
        // );
        Pose3d questPose3d = robotPose3d.plus(LocalizationConstants.robotToQuest);
        questNavIO.resetPose(questPose3d);
        // LocalizationConstants.robotToQuest = questPose3d.minus(robotPose3d);
        // Pose3d questPose3d = robotPose3d.plus(LocalizationConstants.robotToQuest);
        // questNavIO.resetPose(questPose3d);
      }
    } else {
      // DISABLED: High trust in QuestNav (being force-fed odometry), low trust in cameras
      LocalizationConstants.QUESTNAV_STD_DEVS = VecBuilder.fill(0.02, 0.02, 0.035);
      LocalizationConstants.cameraStdDevFactors = new double[] { 1000000 };
    }
    Logger.recordOutput("Localization/updateQuest", updateQuest);
    // Logger.recordOutput("Localization/QuestConnected", questNavIO != null && questNavIO.isConnected());

    // Initialize logging values
    List<Pose3d> allTagPoses = new LinkedList<>();
    List<Pose3d> allRobotPoses = new LinkedList<>();
    List<Pose3d> allRobotPosesAccepted = new LinkedList<>();
    List<Pose3d> allRobotPosesRejected = new LinkedList<>();
    // questNavIO.updateInputs(inputs[inputs.length-1]);
    // Logger.recordOutput("Localization/questActive",
    // inputs[inputs.length-1].connected);

    double minStdDevFactor = Double.MAX_VALUE;

    // Loop over cameras
    for (int cameraIndex = 0; cameraIndex < inputs.length; cameraIndex++) {
      io[cameraIndex].updateInputs(inputs[cameraIndex]);
      Logger.processInputs("Localization/Camera" + cameraIndex, inputs[cameraIndex]);

      // Update disconnected alert
      // disconnectedAlerts[cameraIndex].set(!inputs[cameraIndex].connected);

      // Initialize logging values
      List<Pose3d> tagPoses = new LinkedList<>();
      List<Pose3d> robotPoses = new LinkedList<>();
      List<Pose3d> robotPosesAccepted = new LinkedList<>();
      List<Pose3d> robotPosesRejected = new LinkedList<>();

      // Add tag poses
      for (int tagId : inputs[cameraIndex].tagIds) {
        var tagPose = aprilTagLayout.getTagPose(tagId);
        if (tagPose.isPresent()) {
          tagPoses.add(tagPose.get());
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
            || observation.pose().getY() > aprilTagLayout.getFieldWidth();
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
          "Localization/Camera" + Integer.toString(cameraIndex) + "/RobotPoses",
          robotPoses.toArray(new Pose3d[robotPoses.size()]));

      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
    }

    // Log summary data
    Logger.recordOutput(
        "Localization/Summary/RobotPoses", allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
  }

  @FunctionalInterface
  public static interface VisionConsumer {
    public void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }
}
