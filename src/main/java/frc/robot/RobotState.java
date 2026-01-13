package frc.robot;

import static frc.robot.subsystems.localization.VisionConstants.PHOTON_TEST_CAMERA;
import static frc.robot.subsystems.localization.VisionConstants.robotToPhotonTestCamera;

import java.util.List;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.subsystems.localization.Vision;
import frc.robot.subsystems.localization.VisionIOQuestNav;

public class RobotState {

    private Vision vision;

    public RobotState() {
        vision =
            new Vision(
                // new Vision.VisionConsumer() {
                //   @Override
                //   public void accept(
                //       Pose2d visionRobotPoseMeters,
                //       double timestampSeconds,
                //       Matrix<N3, N1> visionMeasurementStdDevs) {
                //     drive.addVisionMeasurement(
                //         visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
                //   }

                //   @Override
                //   public void updateOdometryFromQuestNav(
                //       Pose2d questNavPose, double timestampSeconds) {
                //     drive.updateOdometryFromQuestNav(questNavPose, timestampSeconds);
                //   }
                // }
                null,
                new VisionIOQuestNav("questnav"),
                null);
    }
}