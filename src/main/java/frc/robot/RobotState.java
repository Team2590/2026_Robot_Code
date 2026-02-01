package frc.robot;

import java.util.List;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.commands.Aim;
import frc.robot.generated.TunerConstantsWrapper;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.flywheel.Flywheel;
import frc.robot.subsystems.flywheel.FlywheelIOSim;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodIOSim;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.intake_arm.IntakeArm;
import frc.robot.subsystems.intake_arm.IntakeArmIOSim;
import frc.robot.subsystems.localization.Localization;
import frc.robot.subsystems.localization.LocalizationConstants;
import frc.robot.subsystems.localization.LocalizationIO;
import frc.robot.subsystems.localization.LocalizationIOPhotonVision;
import frc.robot.subsystems.localization.LocalizationIOPhotonVision.CameraConfig;
import frc.robot.subsystems.localization.LocalizationIOPhotonVisionSim;
import frc.robot.subsystems.localization.LocalizationIOQuestNav;
import frc.robot.subsystems.spindexer.Spindexer;
import frc.robot.subsystems.spindexer.SpindexerIOSim;
import frc.robot.subsystems.spindexer.SpindexerIOTalonFX;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.feeder.FeederIOSim;
import frc.robot.subsystems.feeder.FeederIOTalonFX;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIOSim;
import frc.robot.util.RobotZone;
import frc.robot.util.ShootWhileMove;
import frc.robot.util.ShootWhileMove.ShootWhileMoveOutputs;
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
    private static Turret turret;
    @Getter
    private static Hood hood;
    @Getter
    private static Flywheel flywheel;
    @Getter
    private static Feeder feeder;

    private Pose3d[] componentPoses = {new Pose3d(0, -0.15, 0.17, new Rotation3d()), new Pose3d(0.07, -0.34, 0.17, new Rotation3d())};
    @Getter
    private static Localization localization;

    private ShootWhileMoveOutputs shootWhileMoveOutputs;

    public RobotState() {
        constantsWrapper = new TunerConstantsWrapper();
        switch (Constants.currentMode) {
            case MARVIN:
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
                    new LocalizationIOPhotonVision(List.of(new CameraConfig(LocalizationConstants.PHOTON_TEST_CAMERA_NAME, LocalizationConstants.robotToPhotonTestCamera))));
                // Simulated subsystems
                intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1),
                        new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
                intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1),
                        new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1));
                spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
                feeder = new Feeder(new FeederIOSim(DCMotor.getFalcon500(1), 1, 1));
                turret = new Turret(new TurretIOSim(DCMotor.getFalcon500(1), 1, 1));
                hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
                flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
                break;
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
                    new LocalizationIOPhotonVision(List.of(new CameraConfig(LocalizationConstants.PHOTON_TEST_CAMERA_NAME, LocalizationConstants.robotToPhotonTestCamera))));

                intake = new Intake(new IntakeIOTalonFX(10, "Takeover", 20, true, false, 3),
                                new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
                spindexer = new Spindexer(new SpindexerIOTalonFX(6, "Takeover", 20, true, false, 10));
                feeder = new Feeder(new FeederIOTalonFX(38, "Takeover", 20, true, false, 3));

                // Simulated subsystems
                intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1),
                        new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1));
                turret = new Turret(new TurretIOSim(DCMotor.getFalcon500(1), 1, 1));
                hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
                flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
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
                localization = new Localization(
                    drive::addVisionMeasurement,
                    null,
                    new LocalizationIOPhotonVisionSim(List.of(new CameraConfig(LocalizationConstants.PHOTON_TEST_CAMERA_NAME, LocalizationConstants.robotToPhotonTestCamera)), () -> drive.getPose()));
                spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
                feeder = new Feeder(new FeederIOSim(DCMotor.getFalcon500(1), 1, 1));
                turret = new Turret(new TurretIOSim(DCMotor.getFalcon500(1), 1, 1));
                hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
                flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
                break;
            default:
                intake = null;
                intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1),
                        new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1));
                spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
                feeder = new Feeder(new FeederIOSim(DCMotor.getFalcon500(1), 1, 1));
                turret = new Turret(new TurretIOSim(DCMotor.getFalcon500(1), 1, 1));
                hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
                flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
                drive = new Drive(new GyroIO() {

                }, new ModuleIOSim(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                break;
        }

        RobotContainer.configureBindings();
    }

    @Override
    public void periodic() {
        Logger.recordOutput("sim/componentPoses", componentPoses);
        shootWhileMoveOutputs = ShootWhileMove.updateOutputs();
        drive.periodic();
        updateComponentPoses();
        updateAim();
        Logger.recordOutput("Odometry/Zone", RobotZone.getZone());
    }

    public void updateComponentPoses() {
        componentPoses[1] = new Pose3d(componentPoses[1].getTranslation(), turret.getTurretRotation3d());
    }

    public void updateAim() {
  //      CommandScheduler.getInstance().schedule(new Aim(shootWhileMoveOutputs));
    }
}
