package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.RobotZone.Zones;
import org.littletonrobotics.junction.Logger;

public final class UnderTrenchUtil {
  private static final LoggedTunableNumber predictionHorizonSeconds =
      new LoggedTunableNumber("Hood/TrenchPredictionHorizonSeconds", 1.0);

  private UnderTrenchUtil() {}

  public static boolean trenchOverrideActive(Pose2d currentPose, ChassisSpeeds chassisSpeeds) {
    return trenchOverrideActive(currentPose, chassisSpeeds, predictionHorizonSeconds.get());
  }

  public static boolean trenchOverrideActive(
      Pose2d currentPose,
      ChassisSpeeds chassisSpeeds,
      double horizonSeconds) {
    Pose2d predictedPose = RobotZone.predictPose(currentPose, chassisSpeeds, horizonSeconds);
    Zones predictedZone = RobotZone.getZoneAt(predictedPose);
    Logger.recordOutput("Odometry/PredictedZone", predictedZone.toString());
    Logger.recordOutput("Odometry/PredictedPose", predictedPose);

    boolean startInTrench = RobotZone.getZoneAt(currentPose) == Zones.TRENCH;
    boolean trenchSoon =
        !startInTrench && RobotZone.willCrossTrenchBetween(currentPose, predictedPose);
    Logger.recordOutput("Hood/TrenchOverrideActive", trenchSoon);
    return trenchSoon;
  }
}
