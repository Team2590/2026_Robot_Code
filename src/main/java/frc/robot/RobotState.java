package frc.robot;

import java.util.ArrayList;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

import java.util.List;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.commands.Aim;
import frc.robot.commands.FeederDefaultCommand;
import frc.robot.commands.FlywheelDefaultCommand;
import frc.robot.commands.IntakeDefaultCommand;
import frc.robot.commands.SpindexerDefaultCommand;
import frc.robot.commands.TurretDefaultCommand;
import frc.robot.generated.TunerConstantsWrapper;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.flywheel.Flywheel;
import frc.robot.subsystems.flywheel.FlywheelIO;
import frc.robot.subsystems.flywheel.FlywheelIOSim;
import frc.robot.subsystems.flywheel.FlywheelIOTalonFX;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodIO;
import frc.robot.subsystems.hood.HoodIO.HoodIOInputs;
import frc.robot.subsystems.hood.HoodIOSim;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.intake_arm.IntakeArm;
import frc.robot.subsystems.intake_arm.IntakeArmIO;
import frc.robot.subsystems.intake_arm.IntakeArmIO.IntakeArmIOInputs;
import frc.robot.subsystems.intake_arm.IntakeArmIOSim;
import frc.robot.subsystems.localization.Localization;
import frc.robot.subsystems.localization.LocalizationConstants;
import frc.robot.subsystems.localization.LocalizationIOPhotonVision;
import frc.robot.subsystems.localization.LocalizationIOPhotonVision.CameraConfig;
import frc.robot.subsystems.localization.LocalizationIOPhotonVisionSim;
import frc.robot.subsystems.localization.LocalizationIOQuestNav;
import frc.robot.subsystems.spindexer.Spindexer;
import frc.robot.subsystems.spindexer.SpindexerIO;
import frc.robot.subsystems.spindexer.SpindexerIOSim;
import frc.robot.subsystems.spindexer.SpindexerIOTalonFX;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.feeder.FeederIO;
import frc.robot.subsystems.feeder.FeederIOSim;
import frc.robot.subsystems.feeder.FeederIOTalonFX;
import frc.robot.subsystems.fuel_detection.FuelDetection;
import frc.robot.subsystems.fuel_detection.FuelDetectionIOPhotonVision;
import frc.robot.subsystems.fuel_detection.FuelDetectionConstants;
import frc.robot.subsystems.fuel_detection.FuelDetectionIOPhotonVisionSim;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.turret.TurretIO.TurretIOInputs;
import frc.robot.subsystems.turret.TurretIOSim;
import frc.robot.subsystems.turret.TurretIOTalonFX;
import frc.robot.subsystems.climb.Climb;
import frc.robot.subsystems.climb.ClimbIOSim;
import frc.robot.subsystems.climb.ClimbIOTalonFX;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotDirection;
import frc.robot.util.ShootWhileMove;
import frc.robot.util.ShootWhileMove.ShootWhileMoveOutputs;
import frc.robot.util.AllianceShiftUtil;
import frc.robot.util.FuelVisualizer;
import lombok.Getter;
import lombok.Setter;

public class RobotState extends SubsystemBase {
    public enum ShootTarget {
        SCORING_HUB,
        PASSING_OUTPOST,
        PASSING_DEPOT,
        NONE
  public enum ShootTarget {
    SCORING_HUB,
    PASSING_OUTPOST,
    PASSING_DEPOT,
    NONE
  }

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
  private static FuelDetection fuelDetection;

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

  private Pose3d[] componentPoses = { new Pose3d(0.1854, -0.01, 0.38, new Rotation3d(0, 0, Units.degreesToRadians(95))), new Pose3d(0.04, -0.06, 0.5, new Rotation3d(0, 0, Units.degreesToRadians(-90))) };
  private final Translation3d HOOD_OFFSET_FROM_TURRET = new Translation3d(0.1146, 0.028, 0.08);
  private final Rotation3d TURRET_CAD_ROTATION = new Rotation3d(0, 0, Units.degreesToRadians(95));
  @Getter
  private static Localization localization;

  static @Getter
  private ShootWhileMoveOutputs shootWhileMoveOutputs = new ShootWhileMoveOutputs();

  @Setter
  @Getter
  private static ShootTarget shootTarget;

  @Getter
  private static final Map<Integer, Pose3d> fuelPoses = new ConcurrentHashMap<>();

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
        localization = new Localization(
            drive::addVisionMeasurement,
            new LocalizationIOQuestNav("questnav"),
            new LocalizationIOPhotonVision(List.of(new CameraConfig(LocalizationConstants.PHOTON_TEST_CAMERA_NAME, LocalizationConstants.robotToPhotonTestCamera))));
        // Simulated subsystems
        intake = new Intake(new IntakeIO(){
            public void stop(){}
            public void setVoltage(double voltage){}
            public void updateInputs(IntakeIOInputs io){}
            public void resetRotationCount(){}
        }, new IntakeIO(){
            public void stop(){}
            public void setVoltage(double voltage){}
            public void updateInputs(IntakeIOInputs io){}
            public void resetRotationCount(){}
        });
        spindexer = new Spindexer(new SpindexerIO() {
            public void stop(){}
            public void setVoltage(double voltage){}
            public void updateInputs(SpindexerIOInputs io){}
        });
        feeder = new Feeder(new FeederIO() {
            public void stop(){}
            public void setVoltage(double voltage){}
            public void updateInputs(FeederIOInputs io){}
        });
        flywheel = new Flywheel(new FlywheelIO() {
            public void stop(){}
            public void updateInputs(FlywheelIOInputs io){}
            public void setRPM(double rpm){}
            public void setRPMTuning(){}
        });
        intakeArm = new IntakeArm(new IntakeArmIO() {
            public void stop(){}
            public void setVoltage(double voltage){}
            public void setPosition(double positionDegrees){}
            public void updateInputs(IntakeArmIOInputs io){}
            public void resetRotationCount(){}
        }, new IntakeArmIO() {
            public void stop(){}
            public void setVoltage(double voltage){}
            public void setPosition(double positionDegrees){}
            public void updateInputs(IntakeArmIOInputs io){}
            public void resetRotationCount(){}
        });
        turret = new Turret(new TurretIO(){
            public void stop(){}
            public void setPositionDegrees(double positionDegrees){}
            public void updateInputs(TurretIOInputs inputs){}
            public void resetRotationCount(){}
            public void resetPositionDegreesAbsolute(double positionDegrees){}
            public void setPositionDegreesTuning(){}
        });
        hood = new Hood(new HoodIO() {
            public void updateInputs(HoodIOInputs inputs){}
            public void stop(){}
            public void resetRotationCount(){}
            public void setPositionDegrees(double degrees){}
        });
        // No climb hardware on Marvin/Milano yet — keep disabled to avoid testing issues/NPEs.
        climb = null; //new Climb(new ClimbIOSim(DCMotor.getFalcon500(2), 1, 1));
        fuelDetection = new FuelDetection(
            new FuelDetectionIOPhotonVision(
                new String[]{"HD_Pro_Webcam_C920 (1)"},
                new Transform3d[]{new Transform3d(Units.inchesToMeters(0), Units.inchesToMeters(-12), Units.inchesToMeters(18), new Rotation3d(0, Units.degreesToRadians(24), -Math.PI/2))}
            )
        );
        break;
      case MILANO:
        drive = new Drive(
            new GyroIOPigeon2(),
            new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
            new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
            constantsWrapper);

        intake = new Intake(new IntakeIOTalonFX(10, "Takeover", 20, true, false, 3), new IntakeIO(){
            public void stop(){}
            public void setVoltage(double voltage){}
            public void updateInputs(IntakeIOInputs io){}
            public void resetRotationCount(){}
        });
        spindexer = new Spindexer(new SpindexerIOTalonFX(6, "Takeover", 20, true, false, 10));
        feeder = new Feeder(new FeederIOTalonFX(38, "Takeover", 20, true, false, 3));
        // No climb hardware on Marvin/Milano yet — keep disabled to avoid testing issues/NPEs.
        climb = null; //new Climb(new ClimbIOTalonFX(0, 0, "Takeover", 20, false, false, true, 1.0));

        // Simulated subsystems
        localization = new Localization(
            drive::addVisionMeasurement,
            new LocalizationIOQuestNav("questnav"),
            new LocalizationIOPhotonVisionSim(List.of(), () -> drive.getPose()));
        flywheel = new Flywheel(new FlywheelIOTalonFX(0, "Takeover", 13, "Takeover", 0, true, false, 1.3, true));
        intakeArm = new IntakeArm(new IntakeArmIO() {
            public void stop(){}
            public void setVoltage(double voltage){}
            public void setPosition(double positionDegrees){}
            public void updateInputs(IntakeArmIOInputs io){}
            public void resetRotationCount(){}
        }, new IntakeArmIO() {
            public void stop(){}
            public void setVoltage(double voltage){}
            public void setPosition(double positionDegrees){}
            public void updateInputs(IntakeArmIOInputs io){}
            public void resetRotationCount(){}
        });
        turret = new Turret(new TurretIO(){
            public void stop(){}
            public void setPositionDegrees(double positionDegrees){}
            public void updateInputs(TurretIOInputs inputs){}
            public void resetRotationCount(){}
            public void resetPositionDegreesAbsolute(double positionDegrees){}
            public void setPositionDegreesTuning(){}
        });
        hood = new Hood(new HoodIO() {
            public void updateInputs(HoodIOInputs inputs){}
            public void stop(){}
            public void resetRotationCount(){}
            public void setPositionDegrees(double degrees){}
        });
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
        // localization = new Localization(
        //     drive::addVisionMeasurement,
        //     null,
        //     new LocalizationIOPhotonVisionSim(List.of(new CameraConfig(LocalizationConstants.PHOTON_TEST_CAMERA_NAME, LocalizationConstants.robotToPhotonTestCamera)), () -> drive.getPose()));
        spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
        feeder = new Feeder(new FeederIOSim(DCMotor.getFalcon500(1), 1, 1));
        hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
        flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
        // climb = new Climb(new ClimbIOSim(DCMotor.getFalcon500(2), 1, 1));
        // fuelDetection = new FuelDetection(
        //     new FuelDetectionIOPhotonVisionSim(
        //         List.of(
        //           new LocalizationIOPhotonVision.CameraConfig("LeftFuelCamera", FuelDetectionConstants.robotToLeftFuelCam),
        //           new LocalizationIOPhotonVision.CameraConfig("RightFuelCamera", FuelDetectionConstants.robotToRightFuelCam)
        //         ),
        //         () -> drive.getPose()
        //     )
        // );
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
        localization = new Localization(
            drive::addVisionMeasurement,
            null,
            new LocalizationIOPhotonVisionSim(List.of(new CameraConfig(LocalizationConstants.PHOTON_TEST_CAMERA_NAME, LocalizationConstants.robotToPhotonTestCamera)), () -> drive.getPose()));
        spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
        feeder = new Feeder(new FeederIOSim(DCMotor.getFalcon500(1), 1, 1));
        turret = new Turret(new TurretIOSim(DCMotor.getFalcon500(1), 50, 0.05));
        hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
        flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
        climb = new Climb(new ClimbIOSim(DCMotor.getFalcon500(2), 1, 1));
        fuelDetection = new FuelDetection(
            new FuelDetectionIOPhotonVisionSim(
                List.of(
                  new LocalizationIOPhotonVision.CameraConfig("LeftFuelCamera", FuelDetectionConstants.robotToLeftFuelCam),
                  new LocalizationIOPhotonVision.CameraConfig("RightFuelCamera", FuelDetectionConstants.robotToRightFuelCam)
                ),
                () -> drive.getPose()
            )
        );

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
    private static FuelDetection fuelDetection;

    /**
     * Helper for safely checking if the climb subsystem exists.
     * Climb is not initialized on MARVIN/MILANO yet (no hardware)
     * Mainly for NPE prevention
     * 
     * Then to add anything the code we can just do:
     * 
     * if (RobotState.hasClimb()) {
     * RobotState.getClimb().someMethod();
     * }
     */
    public static boolean hasClimb() {
        return climb != null;
    }

    private Pose3d[] componentPoses = {
            new Pose3d(0.1854, -0.01, 0.38, new Rotation3d(0, 0, Units.degreesToRadians(95))),
            new Pose3d(0.04, -0.06, 0.5, new Rotation3d(0, 0, Units.degreesToRadians(-90))) };
    private final Translation3d HOOD_OFFSET_FROM_TURRET = new Translation3d(0.1146, 0.028, 0.08);
    private final Rotation3d TURRET_CAD_ROTATION = new Rotation3d(0, 0, Units.degreesToRadians(95));
    @Getter
    private static Localization localization;

    static @Getter private ShootWhileMoveOutputs shootWhileMoveOutputs = new ShootWhileMoveOutputs();

    @Setter
    @Getter
    private static ShootTarget shootTarget;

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
                localization = new Localization(
                        drive::addVisionMeasurement,
                        new LocalizationIOQuestNav("questnav"),
                        new LocalizationIOPhotonVision(
                                List.of(new CameraConfig(LocalizationConstants.PHOTON_TEST_CAMERA_NAME,
                                        LocalizationConstants.robotToPhotonTestCamera))));
                // Simulated subsystems
                intake = new Intake(new IntakeIO() {
                    public void stop() {
                    }

                    public void setVoltage(double voltage) {
                    }

                    public void updateInputs(IntakeIOInputs io) {
                    }

                    public void resetRotationCount() {
                    }
                }, new IntakeIO() {
                    public void stop() {
                    }

                    public void setVoltage(double voltage) {
                    }

                    public void updateInputs(IntakeIOInputs io) {
                    }

                    public void resetRotationCount() {
                    }
                });
                spindexer = new Spindexer(new SpindexerIO() {
                    public void stop() {
                    }

                    public void setVoltage(double voltage) {
                    }

                    public void updateInputs(SpindexerIOInputs io) {
                    }
                });
                feeder = new Feeder(new FeederIO() {
                    public void stop() {
                    }

                    public void setVoltage(double voltage) {
                    }

                    public void updateInputs(FeederIOInputs io) {
                    }
                });
                flywheel = new Flywheel(new FlywheelIO() {
                    public void stop() {
                    }

                    public void updateInputs(FlywheelIOInputs io) {
                    }

                    public void setRPM(double rpm) {
                    }

                    public void setRPMTuning() {
                    }
                });
                intakeArm = new IntakeArm(new IntakeArmIO() {
                    public void stop() {
                    }

                    public void setVoltage(double voltage) {
                    }

                    public void setPosition(double positionDegrees) {
                    }

                    public void updateInputs(IntakeArmIOInputs io) {
                    }

                    public void resetRotationCount() {
                    }
                }, new IntakeArmIO() {
                    public void stop() {
                    }

                    public void setVoltage(double voltage) {
                    }

                    public void setPosition(double positionDegrees) {
                    }

                    public void updateInputs(IntakeArmIOInputs io) {
                    }

                    public void resetRotationCount() {
                    }
                });
                turret = new Turret(new TurretIO() {
                    public void stop() {
                    }

                    public void setPositionDegrees(double positionDegrees) {
                    }

                    public void updateInputs(TurretIOInputs inputs) {
                    }

                    public void resetRotationCount() {
                    }

                    public void resetPositionDegreesAbsolute(double positionDegrees) {
                    }

                    public void setPositionDegreesTuning() {
                    }
                });
                hood = new Hood(new HoodIO() {
                    public void updateInputs(HoodIOInputs inputs) {
                    }

                    public void stop() {
                    }

                    public void resetRotationCount() {
                    }

                    public void setPositionDegrees(double degrees) {
                    }
                });
                // No climb hardware on Marvin/Milano yet — keep disabled to avoid testing
                // issues/NPEs.
                climb = null; // new Climb(new ClimbIOSim(DCMotor.getFalcon500(2), 1, 1));
                fuelDetection = new FuelDetection(
                        new FuelDetectionIOPhotonVision(
                                new String[] { "HD_Pro_Webcam_C920 (1)" },
                                new Transform3d[] { new Transform3d(Units.inchesToMeters(0), Units.inchesToMeters(-12),
                                        Units.inchesToMeters(18),
                                        new Rotation3d(0, Units.degreesToRadians(24), -Math.PI / 2)) }));
                break;
            case MILANO:
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);

                intake = new Intake(new IntakeIOTalonFX(10, "Takeover", 20, true, false, 3), new IntakeIO() {
                    public void stop() {
                    }

                    public void setVoltage(double voltage) {
                    }

                    public void updateInputs(IntakeIOInputs io) {
                    }

                    public void resetRotationCount() {
                    }
                });
                spindexer = new Spindexer(new SpindexerIOTalonFX(6, "Takeover", 20, true, false, 10));
                feeder = new Feeder(new FeederIOTalonFX(38, "Takeover", 20, true, false, 3));
                // No climb hardware on Marvin/Milano yet — keep disabled to avoid testing
                // issues/NPEs.
                climb = null; // new Climb(new ClimbIOTalonFX(0, 0, "Takeover", 20, false, false, true, 1.0));

                // Simulated subsystems
                localization = new Localization(
                        drive::addVisionMeasurement,
                        new LocalizationIOQuestNav("questnav"),
                        new LocalizationIOPhotonVisionSim(List.of(), () -> drive.getPose()));
                flywheel = new Flywheel(
                        new FlywheelIOTalonFX(0, "Takeover", 13, "Takeover", 0, true, false, 1.3, true));
                intakeArm = new IntakeArm(new IntakeArmIO() {
                    public void stop() {
                    }

                    public void setVoltage(double voltage) {
                    }

                    public void setPosition(double positionDegrees) {
                    }

                    public void updateInputs(IntakeArmIOInputs io) {
                    }

                    public void resetRotationCount() {
                    }
                }, new IntakeArmIO() {
                    public void stop() {
                    }

                    public void setVoltage(double voltage) {
                    }

                    public void setPosition(double positionDegrees) {
                    }

                    public void updateInputs(IntakeArmIOInputs io) {
                    }

                    public void resetRotationCount() {
                    }
                });
                turret = new Turret(new TurretIO() {
                    public void stop() {
                    }

                    public void setPositionDegrees(double positionDegrees) {
                    }

                    public void updateInputs(TurretIOInputs inputs) {
                    }

                    public void resetRotationCount() {
                    }

                    public void resetPositionDegreesAbsolute(double positionDegrees) {
                    }

                    public void setPositionDegreesTuning() {
                    }
                });
                hood = new Hood(new HoodIO() {
                    public void updateInputs(HoodIOInputs inputs) {
                    }

                    public void stop() {
                    }

                    public void resetRotationCount() {
                    }

                    public void setPositionDegrees(double degrees) {
                    }
                });
                break;
            case MEDUSA:
                drive = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFX(constantsWrapper.FrontLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.FrontRight, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackLeft, constantsWrapper),
                        new ModuleIOTalonFX(constantsWrapper.BackRight, constantsWrapper),
                        constantsWrapper);
                turret = new Turret(new TurretIOTalonFX(24, "Takeover", 20, false, true, 9.77777777778, true, 0,
                        -821.9178, 494.31));
                intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1),
                        new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
                intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05),
                        new IntakeArmIOSim(DCMotor.getFalcon500(1), 20, 0.05));
                // localization = new Localization(
                // drive::addVisionMeasurement,
                // null,
                // new LocalizationIOPhotonVisionSim(List.of(new
                // CameraConfig(LocalizationConstants.PHOTON_TEST_CAMERA_NAME,
                // LocalizationConstants.robotToPhotonTestCamera)), () -> drive.getPose()));
                spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
                feeder = new Feeder(new FeederIOSim(DCMotor.getFalcon500(1), 1, 1));
                hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
                flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
                // climb = new Climb(new ClimbIOSim(DCMotor.getFalcon500(2), 1, 1));
                // fuelDetection = new FuelDetection(
                // new FuelDetectionIOPhotonVisionSim(
                // List.of(
                // new LocalizationIOPhotonVision.CameraConfig("LeftFuelCamera",
                // FuelDetectionConstants.robotToLeftFuelCam),
                // new LocalizationIOPhotonVision.CameraConfig("RightFuelCamera",
                // FuelDetectionConstants.robotToRightFuelCam)
                // ),
                // () -> drive.getPose()
                // )
                // );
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
                localization = new Localization(
                        drive::addVisionMeasurement,
                        null,
                        new LocalizationIOPhotonVisionSim(
                                List.of(new CameraConfig(LocalizationConstants.PHOTON_TEST_CAMERA_NAME,
                                        LocalizationConstants.robotToPhotonTestCamera)),
                                () -> drive.getPose()));
                spindexer = new Spindexer(new SpindexerIOSim(DCMotor.getFalcon500(1), 1, 1));
                feeder = new Feeder(new FeederIOSim(DCMotor.getFalcon500(1), 1, 1));
                turret = new Turret(new TurretIOSim(DCMotor.getFalcon500(1), 50, 0.05));
                hood = new Hood(new HoodIOSim(DCMotor.getFalcon500(1), 75.0, 0.01));
                flywheel = new Flywheel(new FlywheelIOSim(1, 0.01));
                climb = new Climb(new ClimbIOSim(DCMotor.getFalcon500(2), 1, 1));
                fuelDetection = new FuelDetection(
                        new FuelDetectionIOPhotonVisionSim(
                                List.of(
                                        new LocalizationIOPhotonVision.CameraConfig("LeftFuelCamera",
                                                FuelDetectionConstants.robotToLeftFuelCam),
                                        new LocalizationIOPhotonVision.CameraConfig("RightFuelCamera",
                                                FuelDetectionConstants.robotToRightFuelCam)),
                                () -> drive.getPose()));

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
                climb = null; // new Climb(new ClimbIOSim(DCMotor.getFalcon500(2), 1, 1));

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
        AllianceShiftUtil.initialize();
    }

    private void initDefaultCommands() {
        intake.setDefaultCommand(new IntakeDefaultCommand());
        spindexer.setDefaultCommand(new SpindexerDefaultCommand());
        feeder.setDefaultCommand(new FeederDefaultCommand());
        flywheel.setDefaultCommand(new FlywheelDefaultCommand());
        turret.setDefaultCommand(new TurretDefaultCommand());
        // this.setDefaultCommand(new Aim());
    }

    @Override
    public void periodic() {
        Logger.recordOutput("sim/componentPoses", componentPoses);
        Logger.recordOutput("sim/fuelPoses", fuelPoses.values().toArray(Pose3d[]::new));
        shootWhileMoveOutputs = ShootWhileMove.updateOutputs();
        updateComponentPoses();
        // updateAim();
        // RobotZone.logZones();
        Logger.recordOutput("Odometry/Zone", RobotZone.getZone());
        Logger.recordOutput("Odometry/Direction", RobotDirection.getDirection());

        AllianceShiftUtil.ShiftInfo shiftInfo = AllianceShiftUtil.getShiftInfo();
        Logger.recordOutput("AllianceShift/Phase", shiftInfo.currentPhase().toString());
        Logger.recordOutput("AllianceShift/ElapsedTime", shiftInfo.elapsedTime());
        Logger.recordOutput("AllianceShift/RemainingTime", shiftInfo.remainingTime());
        Logger.recordOutput("AllianceShift/HubActive", shiftInfo.hubActive());
        Logger.recordOutput("AllianceShift/OurAllianceActiveFirst", AllianceShiftUtil.isOurAllianceActiveFirst());
    }

    public void updateComponentPoses() {
        // componentPoses[0] = turret, componentPoses[1] = hood
        Rotation3d turretRotation = turret.getTurretRotation3d();

        Rotation3d turretFinalRotation = turretRotation.plus(TURRET_CAD_ROTATION);
        componentPoses[0] = new Pose3d(componentPoses[0].getTranslation(), turretFinalRotation);

        Translation3d hoodTranslation = componentPoses[0].getTranslation()
                .plus(HOOD_OFFSET_FROM_TURRET.rotateBy(turretRotation));
        Rotation3d hoodFinalRotation = new Rotation3d(
                hood.getHoodRotation3d().getX(),
                0,
                turretRotation.getZ() + Units.degreesToRadians(90));
        componentPoses[1] = new Pose3d(hoodTranslation, hoodFinalRotation);
    }
}
