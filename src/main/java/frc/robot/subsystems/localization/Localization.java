// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot.subsystems.localization;

import static frc.robot.subsystems.localization.LocalizationConstants.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
// import edu.wpi.first.wpilibj.Alert;
// import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.localization.LocalizationIO.PoseObservationType;
import frc.robot.subsystems.localization.LocalizationIO.LocalizationIOInputs;
import frc.robot.subsystems.localization.FuelDetectionIO.FuelDetectionIOInputs;

import java.util.LinkedList;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class Localization extends SubsystemBase {
  private final VisionConsumer consumer;
  private final LocalizationIOQuestNav questNavIO;
  private final LocalizationIO[] io;
  private final LocalizationIOInputsAutoLogged[] inputs;
  private final FuelDetectionIO fuelDetectionIO;
  private final FuelDetectionIOInputsAutoLogged fuelDetectionInputs
    = new FuelDetectionIOInputsAutoLogged();

  public Localization(VisionConsumer consumer, LocalizationIOQuestNav questNavIO, FuelDetectionIOPhotonVision fuelDetectionIO, LocalizationIO... cameraIOs) {

    this.consumer = consumer;
    this.questNavIO = questNavIO;
    this.fuelDetectionIO = fuelDetectionIO;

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

  public Localization(VisionConsumer consumer, LocalizationIO... io) {
    this(consumer, null, null, io);
  }

  @Override
  public void periodic() {
    // Initialize logging values
    List<Pose3d> allTagPoses = new LinkedList<>();
    List<Pose3d> allRobotPoses = new LinkedList<>();
    List<Pose3d> allRobotPosesAccepted = new LinkedList<>();
    List<Pose3d> allRobotPosesRejected = new LinkedList<>();

    // Update QuestNav if present (it's the last IO if it exists)
    int questNavIndex = questNavIO != null ? io.length - 1 : -1;
    if (questNavIO != null && questNavIndex >= 0 && questNavIndex < inputs.length) {
      questNavIO.updateInputs(inputs[questNavIndex]);
      Logger.recordOutput("Vision/questActive", inputs[questNavIndex].connected);
    }

    // Loop over cameras
    for (int cameraIndex = 0; cameraIndex < inputs.length; cameraIndex++) {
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

        // If QuestNav observation, directly update odometry
        // For other vision observations (e.g., PhotonVision), calculate standard deviations and
        // send as corrections
        double stdDevFactor =
            Math.pow(observation.averageTagDistance(), 2.0) / observation.tagCount();
        double linearStdDev = linearStdDevBaseline * stdDevFactor;
        double angularStdDev = angularStdDevBaseline * stdDevFactor;
        if (observation.type() == PoseObservationType.MEGATAG_2) {
          linearStdDev *= linearStdDevMegatag2Factor;
          angularStdDev *= angularStdDevMegatag2Factor;
        } else if (cameraIndex < cameraStdDevFactors.length) {
          linearStdDev *= cameraStdDevFactors[cameraIndex];
          angularStdDev *= cameraStdDevFactors[cameraIndex];
        }

        if(observation.type() == PoseObservationType.QUESTNAV){
          linearStdDev = LocalizationConstants.QUESTNAV_STD_DEVS.get(0, 0);
          angularStdDev = LocalizationConstants.QUESTNAV_STD_DEVS.get(2, 0);
        }

        // Send vision observation as correction
        consumer.accept(
            observation.pose().toPose2d(),
            observation.timestamp(),
            VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));

        Logger.processInputs("Vision/FuelDetection", fuelDetectionInputs);
        fuelDetectionIO.updateInputs(fuelDetectionInputs);
      }

      // Log camera datadata
      Logger.recordOutput(
          "Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPoses",
          robotPoses.toArray(new Pose3d[robotPoses.size()]));

      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);

      Logger.processInputs("Vision/FuelDetection", (LoggableInputs) fuelDetectionInputs);
    }

    // Log summary data
    Logger.recordOutput(
        "Vision/Summary/RobotPoses", allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
  }

  public static interface VisionConsumer {
    public void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);

    public void updateOdometryFromQuestNav(Pose2d questNavPose, double timestampSeconds);
  }
}
