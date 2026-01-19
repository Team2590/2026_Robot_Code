package frc.robot;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.CommandFactories.ShootingWhileMovingFactory;
import frc.robot.generated.TunerConstantsWrapper;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.flywheel.Flywheel;
import frc.robot.subsystems.flywheel.FlywheelIO;
import frc.robot.subsystems.flywheel.FlywheelIOSim;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodIO;
import frc.robot.subsystems.hood.HoodIOSim;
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
import frc.robot.util.ShootingWhileMoving;
import frc.robot.util.ShootingWhileMoving.ShootingWhileMovingOutputs;
import frc.robot.util.ShootingWhileMovingInputsAutoLogged;
import frc.robot.util.ShootingWhileMovingOutputsAutoLogged;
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
    private static Hood hood;
    @Getter
    private static Turret turret;
    @Getter
    private static Flywheel flywheel;
    @Getter
    private static boolean automatic;
    @Getter
    private static ShootingWhileMovingOutputsAutoLogged shootingOutputs;
    private Command shootingWhileMovingCommand;

    private Pose3d[] componentPoses = { new Pose3d(0, -0.15, 0.17, new Rotation3d()),
            new Pose3d(0.07, -0.34, 0.17, new Rotation3d()) };

    public RobotState() {
        automatic = true;
        constantsWrapper = new TunerConstantsWrapper();
        shootingOutputs = new ShootingWhileMovingOutputsAutoLogged();
        switch (Constants.currentMode) {
            case MARVIN:
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                intake = new Intake(new IntakeIO() {
                }, new IntakeIO() {
                });
                intakeArm = new IntakeArm(new IntakeArmIO() {
                }, new IntakeArmIO() {
                });
                spindexer = new Spindexer(new SpindexerIO() {
                });
                hood = new Hood(new HoodIO() {
                });
                turret = new Turret(new TurretIO() {
                });
                flywheel = new Flywheel(new FlywheelIO() {
                }, new FlywheelIO() {
                });
                break;
            case MILANO:
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                intake = new Intake(new IntakeIO() {
                }, new IntakeIO() {
                });
                intakeArm = new IntakeArm(new IntakeArmIO() {
                }, new IntakeArmIO() {
                });
                spindexer = new Spindexer(new SpindexerIO() {
                });
                hood = new Hood(new HoodIO() {
                });
                turret = new Turret(new TurretIO() {
                });
                flywheel = new Flywheel(new FlywheelIO() {
                }, new FlywheelIO() {
                });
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
                hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 1, 1));
                flywheel = new Flywheel(new FlywheelIOSim(1, 1),
                        new FlywheelIOSim(1, 1));
                turret = new Turret(new TurretIOSim(DCMotor.getFalcon500(1), 1, 1));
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
                hood = new Hood(new HoodIO() {
                });
                turret = new Turret(new TurretIO() {
                });
                flywheel = new Flywheel(new FlywheelIO() {
                }, new FlywheelIO() {
                });
                break;
        }

        RobotContainer.configureBindings();
    }

    @Override
    public void periodic() {
        Logger.recordOutput("sim/componentPoses", componentPoses);

        ShootingWhileMoving.updateInputs(shootingOutputs);
        Logger.processInputs("ShootingOutputs", shootingOutputs);
        if (automatic) {
            shootingWhileMovingCommand = ShootingWhileMovingFactory.shootingWhileMoving(shootingOutputs.turretAngle,
                    shootingOutputs.hoodAngle, shootingOutputs.topspinFlywheelRPM, shootingOutputs.backspinFlywheelRPM);
            CommandScheduler.getInstance().schedule(shootingWhileMovingCommand);
        } else if (CommandScheduler.getInstance().isScheduled(shootingWhileMovingCommand)) {
            CommandScheduler.getInstance().cancel(shootingWhileMovingCommand);
        }
    }
}