package frc.robot;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.generated.TunerConstantsWrapper;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.localization.Localization;
import frc.robot.subsystems.localization.LocalizationConstants;
import frc.robot.subsystems.localization.LocalizationIO;
import frc.robot.subsystems.localization.LocalizationIOQuestNav;
import lombok.Getter;
import frc.robot.subsystems.intake_arm.IntakeArm;
import frc.robot.subsystems.intake_arm.IntakeArmIOSim;
import frc.robot.subsystems.localization.FuelDetectionIOPhotonVision;
import frc.robot.subsystems.spindexer.Spindexer;
import frc.robot.subsystems.spindexer.SpindexerIOSim;
import lombok.Getter;

public class RobotState extends SubsystemBase {
    @Getter
    private static TunerConstantsWrapper constantsWrapper;
    @Getter
    private static Intake intake;
    @Getter
    private static IntakeArm intakeArm;
    @Getter
    private static Pose2d targetRobotPose;
    @Getter
    private static Drive drive;
    @Getter
    private static Spindexer spindexer;
    @Getter
    private static Localization localization;

    public RobotState() {
        constantsWrapper = new TunerConstantsWrapper();
        switch (Constants.currentMode) {
            case MILANO:
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                localization = new Localization(
                    drive::addVisionMeasurement,
                    new LocalizationIOQuestNav("questnav"),
                    new FuelDetectionIOPhotonVision(
                        LocalizationConstants.FUEL_DETECTION_CAMERA_NAMES, 
                        LocalizationConstants.FUEL_DETECTION_ROBOT_TO_CAMERA_TRANSFORMS),
                    new LocalizationIO[0]);
                intake = null;
                intakeArm = null;
                spindexer = null;
                break;
            case SIM:
                intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1),
                        new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
                intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1),
                        new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1));
                drive = new Drive(
                        new GyroIO() {
                        },
                        new ModuleIOSim(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
                break;
            default:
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