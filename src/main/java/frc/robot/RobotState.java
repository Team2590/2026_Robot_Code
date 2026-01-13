package frc.robot;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.localization.Vision;
import frc.robot.subsystems.localization.VisionIOQuestNav;
import lombok.Getter;

public class RobotState {
    @Getter
    private static Intake intake;
    @Getter
    private static Vision vision;

    public RobotState() {
        switch (Constants.currentMode) {
            case MILANO:
                intake = null;
            case SIM:
                intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
                vision = new Vision(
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
}