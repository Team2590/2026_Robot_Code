package frc.robot;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.CommandFactories.SpindexerFactory;
import frc.robot.generated.TunerConstantsWrapper;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake_arm.IntakeArm;
import frc.robot.subsystems.intake_arm.IntakeArmIO;
import frc.robot.subsystems.intake_arm.IntakeArmIOSim;
import frc.robot.subsystems.spindexer.Spindexer;
import frc.robot.subsystems.spindexer.SpindexerIO;
import frc.robot.subsystems.spindexer.SpindexerIOSim;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.turret.TurretIOSim;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodIO;
import frc.robot.subsystems.hood.HoodIOSim;
import frc.robot.subsystems.flywheel.Flywheel;
import frc.robot.subsystems.flywheel.FlywheelIO;
import frc.robot.subsystems.flywheel.FlywheelIOSim;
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

    private Pose3d[] componentPoses = {
        new Pose3d(
            Constants.PhysicalConstants.TOWER_POSE_X,
            Constants.PhysicalConstants.TOWER_POSE_Y,
            Constants.PhysicalConstants.TOWER_POSE_Z,
            new Rotation3d()
        ),
        new Pose3d(
            Constants.PhysicalConstants.TURRET_POSE_X,
            Constants.PhysicalConstants.TURRET_POSE_Y,
            Constants.PhysicalConstants.TURRET_POSE_Z,
            new Rotation3d()
        )
    }; //[0] tower || [1] turret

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
                // Simulated subsystems
                intake = new Intake(
                        new IntakeIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA),
                        new IntakeIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                intakeArm = new IntakeArm(
                        new IntakeArmIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA),
                        new IntakeArmIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                spindexer = new Spindexer(
                        new SpindexerIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                turret = new Turret(
                        new TurretIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                hood = new Hood(
                        new HoodIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                flywheel = new Flywheel(
                        new FlywheelIOSim(Constants.PhysicalConstants.FLYWHEEL_SIM_REDUCTION,
                                Constants.PhysicalConstants.FLYWHEEL_SIM_INERTIA));
                break;
            case MILANO:
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                // Simulated subsystems
                intake = new Intake(
                        new IntakeIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA),
                        new IntakeIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                intakeArm = new IntakeArm(
                        new IntakeArmIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA),
                        new IntakeArmIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                spindexer = new Spindexer(
                        new SpindexerIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                turret = new Turret(
                        new TurretIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                hood = new Hood(
                        new HoodIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                flywheel = new Flywheel(
                        new FlywheelIOSim(Constants.PhysicalConstants.FLYWHEEL_SIM_REDUCTION,
                                Constants.PhysicalConstants.FLYWHEEL_SIM_INERTIA));
                break;
            case SIM:
                intake = new Intake(
                        new IntakeIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA),
                        new IntakeIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                intakeArm = new IntakeArm(
                        new IntakeArmIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA),
                        new IntakeArmIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                drive = new Drive(
                        new GyroIO() {
                        },
                        new ModuleIOSim(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOSim(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                spindexer = new Spindexer(
                        new SpindexerIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                turret = new Turret(
                        new TurretIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                hood = new Hood(
                        new HoodIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                flywheel = new Flywheel(
                        new FlywheelIOSim(Constants.PhysicalConstants.FLYWHEEL_SIM_REDUCTION,
                                Constants.PhysicalConstants.FLYWHEEL_SIM_INERTIA));
                break;
            default:
                intake = null;
                intakeArm = new IntakeArm(
                        new IntakeArmIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA),
                        new IntakeArmIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                spindexer = new Spindexer(
                        new SpindexerIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                turret = new Turret(
                        new TurretIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                hood = new Hood(
                        new HoodIOSim(DCMotor.getFalcon500(Constants.PhysicalConstants.SIM_MOTOR_COUNT),
                                Constants.PhysicalConstants.SIM_GEAR_RATIO,
                                Constants.PhysicalConstants.SIM_INERTIA));
                flywheel = new Flywheel(
                        new FlywheelIOSim(Constants.PhysicalConstants.FLYWHEEL_SIM_REDUCTION,
                                Constants.PhysicalConstants.FLYWHEEL_SIM_INERTIA));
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
        CommandScheduler.getInstance().schedule((SpindexerFactory.runSpindexer()));
        drive.periodic();
        updateComponentPoses();
    }

    public void updateComponentPoses() {
        componentPoses[1] = new Pose3d(componentPoses[1].getTranslation(), turret.getTurretRotation3d());
    }
}