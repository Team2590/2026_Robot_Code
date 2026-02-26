package frc.robot;

import java.util.List;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.commands.Aim;
import frc.robot.commands.FeederDefaultCommand;
import frc.robot.commands.FlywheelDefaultCommand;
import frc.robot.commands.IntakeDefaultCommand;
import frc.robot.commands.SpindexerDefaultCommand;
// import frc.robot.commands.TurretDefaultCommand;
import frc.robot.generated.TunerConstantsWrapper;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.flywheel.Flywheel;
import frc.robot.subsystems.flywheel.FlywheelIOSim;
import frc.robot.subsystems.flywheel.FlywheelIOTalonFX;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodIOSim;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.intake_arm.IntakeArm;
import frc.robot.subsystems.intake_arm.IntakeArmIOSim;
import frc.robot.subsystems.localization.LocalizationConstants;
import frc.robot.subsystems.localization.PhotonRunnable;
import frc.robot.subsystems.localization.PhotonRunnableSim;
import frc.robot.subsystems.localization.QuestNavRunnable;
import frc.robot.subsystems.spindexer.Spindexer;
import frc.robot.subsystems.spindexer.SpindexerIOSim;
import frc.robot.subsystems.spindexer.SpindexerIOTalonFX;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.feeder.FeederIOSim;
import frc.robot.subsystems.feeder.FeederIOTalonFX;
import frc.robot.subsystems.fuel_detection.FuelDetectionConstants;
import frc.robot.subsystems.fuel_detection.FuelDetectionRunnable;
import frc.robot.subsystems.fuel_detection.FuelDetectionRunnableSim;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIOSim;
import frc.robot.subsystems.turret.TurretIOTalonFX;
import frc.robot.subsystems.climb.Climb;
import frc.robot.subsystems.climb.ClimbIOSim;
import frc.robot.subsystems.climb.ClimbIOTalonFX;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotDirection;
import frc.robot.util.ShootWhileMove;
import frc.robot.util.ShootWhileMove.ShootWhileMoveOutputs;
import lombok.Getter;

import edu.wpi.first.wpilibj.DriverStation;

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
  @Getter
  private static Climb climb;
  @Getter
  private static PhotonRunnable[] photonRunnables;
  @Getter
  private static QuestNavRunnable questNavRunnable;
  @Getter
  private static FuelDetectionRunnable fuelDetectionRunnable;
  @Getter
  private static PhotonRunnableSim[] photonRunnablesSim;
  @Getter
  private static FuelDetectionRunnableSim fuelDetectionRunnableSim;

  private Notifier[] photonSimNotifiers;
  private Notifier localizationNotifier;
  private boolean localizationNotifierStarted = false;

  /**
   * Helper for safely checking if the climb subsystem exists.
   * Climb is not initialized on MARVIN/MILANO yet (no hardware)
   * Mainly for NPE prevention
   * 
   * Then to add anything the code we can just do:
   * 
   * if (RobotState.hasClimb()) {
        RobotState.getClimb().someMethod();
       }
   */
  public static boolean hasClimb() {
    return climb != null;
  }

  private Pose3d[] componentPoses = { new Pose3d(0, -0.15, 0.17, new Rotation3d()),
      new Pose3d(0.07, -0.34, 0.17, new Rotation3d()) };

  static @Getter
  private ShootWhileMoveOutputs shootWhileMoveOutputs = new ShootWhileMoveOutputs();

  public RobotState() {
    constantsWrapper = new TunerConstantsWrapper();
    switch (SubsystemConstants.currentMode) {
      case MARVIN:
        drive = new Drive(
            new GyroIOPigeon2(),
            new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
            constantsWrapper);
        // Simulated subsystems
        intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1),
            new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
        intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05),
            new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05));
        spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
        feeder = new Feeder(new FeederIOSim(DCMotor.getFalcon500(1), 1, 1));
        turret = new Turret(new TurretIOSim(DCMotor.getFalcon500(1), 50, 0.05));
        hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
        flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
        // No climb hardware on Marvin/Milano yet — keep disabled to avoid testing issues/NPEs.
        climb = null; //new Climb(new ClimbIOSim(DCMotor.getFalcon500(2), 1, 1));

        // initMarvinLocalization();
        break;
      case MILANO:
        drive = new Drive(
            new GyroIOPigeon2(),
            new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
            constantsWrapper);
        intake = new Intake(new IntakeIOTalonFX(10, "Takeover", 20, true, false, 3),
            new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
        spindexer = new Spindexer(new SpindexerIOTalonFX(6, "Takeover", 20, true, false, 10));
        feeder = new Feeder(new FeederIOTalonFX(38, "Takeover", 20, true, false, 3));
        // No climb hardware on Marvin/Milano yet — keep disabled to avoid testing issues/NPEs.
        climb = null; //new Climb(new ClimbIOTalonFX(0, 0, "Takeover", 20, false, false, true, 1.0));
        intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05),
            new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05));
        turret = new Turret(new TurretIOSim(DCMotor.getFalcon500(1), 50, 0.05));
        hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
        flywheel = new Flywheel(new FlywheelIOTalonFX(0, "Takeover", 13, "Takeover", 0, true, false, 1.3, true));
        break;
      case MEDUSA:
        drive = new Drive(
            new GyroIOPigeon2(),
            new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
            constantsWrapper);
        turret = new Turret(new TurretIOTalonFX(24, "Takeover", 20, false, true, 9.77777777778, true, 0, -821.9178, 494.31));
        intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1),
            new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
        intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05),
            new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05));
        spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
        feeder = new Feeder(new FeederIOSim(DCMotor.getFalcon500(1), 1, 1));
        hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
        flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
        // climb = new Climb(new ClimbIOSim(DCMotor.getFalcon500(2), 1, 1));
        break;
      case SIM:
        intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1),
            new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
        intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05),
            new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05));
        drive = new Drive(
            new GyroIO() {
            },
            new ModuleIOSim(constantsWrapper.FrontLeft, constantsWrapper),
            new ModuleIOSim(constantsWrapper.FrontRight, constantsWrapper),
            new ModuleIOSim(constantsWrapper.BackLeft, constantsWrapper),
            new ModuleIOSim(constantsWrapper.BackRight, constantsWrapper),
            constantsWrapper);
        spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
        feeder = new Feeder(new FeederIOSim(DCMotor.getFalcon500(1), 1, 1));
        turret = new Turret(new TurretIOSim(DCMotor.getFalcon500(1), 50, 0.05));
        hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
        flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
        climb = new Climb(new ClimbIOSim(DCMotor.getFalcon500(2), 1, 1));

        initSimLocalization();

        break;
      default:
        intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1),
            new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
        intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05),
            new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05));
        spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
        feeder = new Feeder(new FeederIOSim(DCMotor.getFalcon500(1), 1, 1));
        turret = new Turret(new TurretIOSim(DCMotor.getFalcon500(1), 50, 0.05));
        hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
        flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
        climb = null; //new Climb(new ClimbIOSim(DCMotor.getFalcon500(2), 1, 1));

        drive = new Drive(new GyroIO() {  

        }, new ModuleIOSim(constantsWrapper.FrontLeft, constantsWrapper),
            new ModuleIOSim(constantsWrapper.FrontRight, constantsWrapper),
            new ModuleIOSim(constantsWrapper.BackLeft, constantsWrapper),
            new ModuleIOSim(constantsWrapper.BackRight, constantsWrapper),
            constantsWrapper);
        break;
    }

    RobotContainer.configureBindings();
    initDefaultCommands();
  }

  private void initDefaultCommands() {
    intake.setDefaultCommand(new IntakeDefaultCommand());
    spindexer.setDefaultCommand(new SpindexerDefaultCommand());
    feeder.setDefaultCommand(new FeederDefaultCommand());
    flywheel.setDefaultCommand(new FlywheelDefaultCommand());
    // turret.setDefaultCommand(new TurretDefaultCommand());
  }

    @Override
    public void periodic() {
        Logger.recordOutput("sim/componentPoses", componentPoses);
        shootWhileMoveOutputs = ShootWhileMove.updateOutputs();
        updateComponentPoses();
        updateDriveVisionMeasurements();
        // updateAim();
        Logger.recordOutput("Odometry/Zone", RobotZone.getZone());
        Logger.recordOutput("Odometry/Direction", RobotDirection.getDirection());
    }

  public void updateComponentPoses() {
    componentPoses[1] = new Pose3d(componentPoses[1].getTranslation(), turret.getTurretRotation3d());
  }

  private void updateDriveVisionMeasurements() {
    if (drive == null) {
      return;
    }
    if (photonRunnables != null) {
      for (var photonRunnable : photonRunnables) {
        if (photonRunnable == null) {
          continue;
        }
        var visionUpdate = photonRunnable.grabLatestVisionUpdate();
        if (visionUpdate != null) {
          drive.addVisionMeasurement(
              visionUpdate.pose(), visionUpdate.timestamp(), visionUpdate.stdDevs());
        }
      }
    }

    if (questNavRunnable != null) {
      var questUpdate = questNavRunnable.grabLatestVisionUpdate();
      if (questUpdate != null) {
        drive.addVisionMeasurement(
            questUpdate.pose(), questUpdate.timestamp(), questUpdate.stdDevs());
      }
    }
  }

  private void initMarvinLocalization() {
    String[] cameraNames = LocalizationConstants.PHOTON_CAMERA_NAMES;
    Transform3d[] cameraTransforms = LocalizationConstants.ROBOT_TO_PHOTON_CAMERA_TRANSFORMS;
    int cameraCount = Math.min(cameraNames.length, cameraTransforms.length);
    photonRunnables = new PhotonRunnable[cameraCount];
    for (int i = 0; i < cameraCount; i++) {
      photonRunnables[i] = new PhotonRunnable(cameraNames[i], cameraTransforms[i]);
    }

    questNavRunnable = new QuestNavRunnable("questnav");

    // fuelDetectionRunnable = new FuelDetectionRunnable();
    startLocalizationNotifier(0.04);
  }

  private void startLocalizationNotifier(double periodSeconds) {
    if (localizationNotifier == null) {
      localizationNotifier =
          new Notifier(
              () -> {
                if (photonRunnables != null) {
                  for (var photonRunnable : photonRunnables) {
                    if (photonRunnable != null) {
                      photonRunnable.run();
                    }
                  }
                }
                if (questNavRunnable != null) {
                  questNavRunnable.run();
                }
                if (fuelDetectionRunnable != null) {
                  fuelDetectionRunnable.run();
                }
              });
      localizationNotifier.setName("LocalizationRunnable");
    }
    if (!localizationNotifierStarted) {
      localizationNotifier.startPeriodic(periodSeconds);
      localizationNotifierStarted = true;
    }
  }

  private void initSimLocalization() {
    String[] cameraNames = LocalizationConstants.PHOTON_CAMERA_NAMES;
    Transform3d[] cameraTransforms = LocalizationConstants.ROBOT_TO_PHOTON_CAMERA_TRANSFORMS;
    int cameraCount = Math.min(cameraNames.length, cameraTransforms.length);
    photonRunnablesSim = new PhotonRunnableSim[cameraCount];
    photonSimNotifiers = new Notifier[cameraCount];
    for (int i = 0; i < cameraCount; i++) {
      photonRunnablesSim[i] =
          new PhotonRunnableSim(cameraNames[i], cameraTransforms[i], drive::getPose);
      final int index = i;
      photonSimNotifiers[i] =
          new Notifier(
              () -> {
                photonRunnablesSim[index].run();
              });
      photonSimNotifiers[i].setName("PhotonRunnableSim-" + cameraNames[i]);
      photonSimNotifiers[i].startPeriodic(0.04);
    }

    fuelDetectionRunnableSim = new FuelDetectionRunnableSim(drive::getPose);
    fuelDetectionRunnableSim.startPeriodic(0.04);
  }

  // public void updateAim() {
  //   // CommandScheduler.getInstance().schedule(new Aim(shootWhileMoveOutputs));
  // }
}
