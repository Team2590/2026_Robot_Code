package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.localization.Localization;
import frc.robot.subsystems.localization.VisionIOQuestNav;
import lombok.Getter;

public class RobotState extends SubsystemBase {
    @Getter
    private static Intake intake;
    @Getter
    private static Localization localization;
    @Getter static Pose2d targetRobotPose;

    public RobotState() {
        switch (Constants.currentMode) {
            case MILANO:
                intake = null;
            case SIM:
                intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
                localization = new Localization(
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

    @Override
    public void periodic() {
        // TODO Auto-generated method stub
        super.periodic();
    }
}