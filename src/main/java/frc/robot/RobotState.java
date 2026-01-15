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
import frc.robot.subsystems.localization.VisionIOQuestNav;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIOSim;
import frc.robot.subsystems.shooter.ShooterIOTalonFX;
import lombok.Getter;

public class RobotState extends SubsystemBase {
    @Getter
    private static TunerConstantsWrapper constantsWrapper;
    @Getter
    private static Intake intake;
    @Getter
    private static Localization localization;
    @Getter
    private static Pose2d targetRobotPose;
    @Getter
    private static Drive drive;
    @Getter
    private static Shooter shooter;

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
                        new VisionIOQuestNav("questnav"));
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                intake = null;
                // Shooter: CAN IDs 20 (flywheel), 21 (feeder), 1.5:1 and 3:1 reductions
                shooter = new Shooter(
                        new ShooterIOTalonFX(20, 21, "canivore", 1.5, 3.0));
                break;
            case SIM:
                localization = null;
                intake = null;
                shooter = new Shooter(new ShooterIOSim());
                drive = new Drive(
                        new GyroIO() {
                        },
                        new ModuleIOSim(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                break;
            default:
                localization = null;
                intake = null;
                shooter = null;
                break;
        }

        RobotContainer.configureBindings();
    }

    @Override
    public void periodic() {
        drive.periodic();
        if (shooter != null) {
            shooter.periodic();
        }
    }
}