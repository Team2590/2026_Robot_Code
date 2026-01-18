package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.generated.TunerConstantsWrapper;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.localization.Localization;
import frc.robot.subsystems.localization.LocalizationConstants;
import frc.robot.subsystems.localization.LocalizationIOQuestNav;
import lombok.Getter;
import frc.robot.subsystems.objectdetection.FuelDetectionIOPhotonVision;
import frc.robot.subsystems.objectdetection.FuelDetectionIOSim;
import frc.robot.subsystems.objectdetection.FuelDetection;

public class RobotState extends SubsystemBase {
    @Getter
    private static TunerConstantsWrapper constantsWrapper;
    @Getter
    private static Intake intake;
    @Getter
    private static Localization localization;
    @Getter
    private static FuelDetection fuelDetection;
    @Getter
    private static Pose2d targetRobotPose;
    @Getter
    private static Drive drive;

    public RobotState() {
        constantsWrapper = new TunerConstantsWrapper();
        switch (Constants.currentMode) {
            case MILANO:
                localization = new Localization(
                        // new Vision.VisionConsumer() {
                        // @Override
                        // public void accept(
                        // Pose2d visionRobotPoseMeters,
                        // double timestampSeconds,
                        // Matrix<N3, N1> visionMeasurementStdDevs) {
                        // drive.addVisionMeasurement(
                        // visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
                        // }
                        // @Override
                        // public void updateOdometryFromQuestNav(
                        // Pose2d questNavPose, double timestampSeconds) {
                        // drive.updateOdometryFromQuestNav(questNavPose, timestampSeconds);
                        // }
                        // }
                        null,
                        new LocalizationIOQuestNav("questnav"));
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                fuelDetection = new FuelDetection(
                        new FuelDetectionIOPhotonVision(
                                LocalizationConstants.FUEL_DETECTION_CAMERA_NAMES,
                                LocalizationConstants.FUEL_DETECTION_ROBOT_TO_CAMERA_TRANSFORMS));
                localization = new Localization(
                        drive::addVisionMeasurement,
                        new LocalizationIOQuestNav("questnav"),
                        null);
                intake = null;
            case SIM:
                localization = null;
                fuelDetection = new FuelDetection(new FuelDetectionIOSim());
                intake = null;
                drive = new Drive(
                        new GyroIO() {
                        },
                        new ModuleIOSim(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
            default:
                localization = null;
                intake = null;
                break;
        }

        RobotContainer.configureBindings();
    }

    @Override
    public void periodic() {
        drive.periodic();
    }
}