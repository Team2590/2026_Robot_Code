package frc.robot;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.CommandFactories.SpindexerFactory;
import frc.robot.generated.TunerConstantsWrapper;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOTalonFXReal;
import frc.robot.subsystems.drive.ModuleIOTalonFXSim;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake_arm.IntakeArm;
import frc.robot.subsystems.intake_arm.IntakeArmIO;
import frc.robot.subsystems.intake_arm.IntakeArmIOSim;
import frc.robot.subsystems.spindexer.Spindexer;
import frc.robot.subsystems.spindexer.SpindexerIO;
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
    
    private SwerveDriveSimulation driveSimulation = null;

    private Pose3d[] componentPoses = { new Pose3d(0, -0.15, 0.17, new Rotation3d()),
            new Pose3d(0.07, -0.34, 0.17, new Rotation3d()) };

    public RobotState() {
        constantsWrapper = new TunerConstantsWrapper();
        switch (Constants.currentMode) {
            case MARVIN:
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFXReal(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOTalonFXReal(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOTalonFXReal(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOTalonFXReal(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                intake = new Intake(new IntakeIO() {
                }, new IntakeIO() {
                });
                intakeArm = new IntakeArm(new IntakeArmIO() {
                }, new IntakeArmIO() {
                });
                spindexer = new Spindexer(new SpindexerIO() {
                });
                break;
            case MILANO:
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFXReal(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOTalonFXReal(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOTalonFXReal(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOTalonFXReal(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                intake = new Intake(new IntakeIO() {
                }, new IntakeIO() {
                });
                intakeArm = new IntakeArm(new IntakeArmIO() {
                }, new IntakeArmIO() {
                });
                spindexer = new Spindexer(new SpindexerIO() {
                });
                break;
            case SIM:
                intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1),
                        new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
                intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1),
                        new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1));
                driveSimulation = new SwerveDriveSimulation(Drive.getMapleSimConfig(), new Pose2d(0, 0, new Rotation2d()));
                SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);
                drive = new Drive(
                        new GyroIOSim(driveSimulation.getGyroSimulation()),
                        new ModuleIOTalonFXSim(
                                constantsWrapper.FrontLeft, driveSimulation.getModules()[0], constantsWrapper),
                        new ModuleIOTalonFXSim(
                                constantsWrapper.FrontRight, driveSimulation.getModules()[1], constantsWrapper),
                        new ModuleIOTalonFXSim(
                                constantsWrapper.BackLeft, driveSimulation.getModules()[2], constantsWrapper),
                        new ModuleIOTalonFXSim(
                                constantsWrapper.BackRight, driveSimulation.getModules()[3], constantsWrapper),
                        constantsWrapper);
                spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
                break;
            default:
                intake = null;
                intakeArm = new IntakeArm(new IntakeArmIO() {
                }, new IntakeArmIO() {
                });
                spindexer = new Spindexer(new SpindexerIO() {
                });
                drive = new Drive(new GyroIO() {

                }, new ModuleIO() {
                }, new ModuleIO() {
                }, new ModuleIO() {
                }, new ModuleIO() {
                }, constantsWrapper);
                break;
        }

        RobotContainer.configureBindings();
    }

    @Override
    public void periodic() {
        Logger.recordOutput("sim/componentPoses", componentPoses);
        CommandScheduler.getInstance().schedule((SpindexerFactory.runSpindexer()));
        SimulatedArena.getInstance().addGamePiece(new RebuiltFuelOnField(new Translation2d(2, 2)));
        drive.periodic();
    }
}