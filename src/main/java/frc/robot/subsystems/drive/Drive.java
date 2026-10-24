package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.generated.TunerConstantsWrapper;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.energy.AdaptiveCurrentLimiter;
import frc.robot.util.energy.CurrentLimits;
import lombok.Setter;

import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Drive extends SubsystemBase {
  private static final double ROBOT_MASS_KG = 74.088;
  private static final double ROBOT_MOI = 6.883;
  private static final double WHEEL_COF = 1.2;
  private static TunerConstantsWrapper constantsWrapper;

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final SysIdRoutine sysId;
  private final SlewRateLimiter vxLimiter = new SlewRateLimiter(5.0);
  private final SlewRateLimiter vyLimiter = new SlewRateLimiter(5.0);
  private final SlewRateLimiter omegaLimiter = new SlewRateLimiter(12.5881168177);

  private SwerveDriveKinematics kinematics;
  private Rotation2d rawGyroRotation = new Rotation2d();
  private final SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
          new SwerveModulePosition(),
          new SwerveModulePosition(),
          new SwerveModulePosition(),
          new SwerveModulePosition()
      };
  // Reused buffers for odometry updates to avoid per-sample allocations
  private final SwerveModulePosition[] odometryModulePositions = new SwerveModulePosition[4];
  private final SwerveModulePosition[] odometryModuleDeltas = new SwerveModulePosition[] {
      new SwerveModulePosition(), new SwerveModulePosition(),
      new SwerveModulePosition(), new SwerveModulePosition()
  };
  private SwerveDrivePoseEstimator poseEstimator;

  /** Scale factor for max velocity (0.0–1.0). Limits top speed from all sources (joystick, paths, autos). */
  @Setter
  public static double maxVelocityScaler = 1;
  @Setter
  public static boolean limitAcceleration = false;

  private final AdaptiveCurrentLimiter currentLimiter = new AdaptiveCurrentLimiter();
  private double adaptiveDriveLimit = CurrentLimits.DRIVE_MAX_AMPS;
  private double adaptiveTurnLimit = CurrentLimits.TURN_MAX_AMPS;
  
  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO,
      TunerConstantsWrapper constantsWrapper) {
    this.gyroIO = gyroIO;
    Drive.constantsWrapper = constantsWrapper;
    modules[0] = new Module(flModuleIO, 0, constantsWrapper.getFrontLeft());
    modules[1] = new Module(frModuleIO, 1, constantsWrapper.getFrontRight());
    modules[2] = new Module(blModuleIO, 2, constantsWrapper.getBackLeft());
    modules[3] = new Module(brModuleIO, 3, constantsWrapper.getBackRight());

    // Usage reporting for swerve template
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_AdvantageKit);
    kinematics = new SwerveDriveKinematics(getModuleTranslations());
    poseEstimator = new SwerveDrivePoseEstimator(
        kinematics, rawGyroRotation, lastModulePositions, new Pose2d());

    // Start odometry thread
    PhoenixOdometryThread.getInstance().start();

    // Configure SysId
    sysId = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,
            null,
            null,
            (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
        new SysIdRoutine.Mechanism(
            (voltage) -> runCharacterization(voltage.in(Volts)), null, this));

  }

  @Override
  public void periodic() {
    odometryLock.lock(); // Prevents odometry updates while reading data
    gyroIO.updateInputs(gyroInputs);
    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    // Log empty setpoint states when disabled
    if (DriverStation.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleState[] {});
    }

    // Update odometry
    double[] sampleTimestamps = modules[0].getOdometryTimestamps(); // All signals are sampled together
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      // Read wheel positions and deltas from each module
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        // Current position from module odometry buffer
        SwerveModulePosition currentPosition = modules[moduleIndex].getOdometryPositions()[i];
        odometryModulePositions[moduleIndex] = currentPosition;

        // Compute delta from last module position, reusing existing objects
        SwerveModulePosition lastPosition = lastModulePositions[moduleIndex];
        SwerveModulePosition delta = odometryModuleDeltas[moduleIndex];
        delta.distanceMeters = currentPosition.distanceMeters - lastPosition.distanceMeters;
        delta.angle = currentPosition.angle;

        // Update last position snapshot
        lastPosition.distanceMeters = currentPosition.distanceMeters;
        lastPosition.angle = currentPosition.angle;
      }

      // Update gyro angle
      if (gyroInputs.connected) {
        // Use the real gyro angle
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // Use the angle delta from the kinematics and module deltas
        Twist2d twist = kinematics.toTwist2d(odometryModuleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      // Apply update
      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, odometryModulePositions);
    }

    updateAdaptiveCurrentLimits();
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param speeds Speeds in meters/sec
   */
  public void runVelocity(ChassisSpeeds speeds) {
    speeds =
        new ChassisSpeeds(
            speeds.vxMetersPerSecond * maxVelocityScaler,
            speeds.vyMetersPerSecond * maxVelocityScaler,
            speeds.omegaRadiansPerSecond * maxVelocityScaler);
    
    if (limitAcceleration) {
      speeds =
        new ChassisSpeeds(
            vxLimiter.calculate(speeds.vxMetersPerSecond),
            vyLimiter.calculate(speeds.vyMetersPerSecond),
            omegaLimiter.calculate(speeds.omegaRadiansPerSecond));
    }

    // Calculate module setpoints
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);
    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, constantsWrapper.kSpeedAt12Volts);

    // Log unoptimized setpoints and setpoint speeds
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);

    // Send setpoints to modules
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    // Log optimized setpoints (runSetpoint mutates each state)
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** Stops the drive. */
  public void stop() {
    runVelocity(new ChassisSpeeds());
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement.
   * The modules will
   * return to their normal orientations the next time a nonzero velocity is
   * requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = getModuleTranslations()[i].getAngle();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
  }

  /**
   * Returns the module states (turn angles and drive velocities) for all of the
   * modules.
   */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  /**
   * Returns the module positions (turn angles and drive positions) for all of the
   * modules.
   */
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  public ChassisSpeeds getChassisSpeeds() {
    return kinematics.toChassisSpeeds(getModuleStates());
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /**
   * Returns the average velocity of the modules in rotations/sec (Phoenix native
   * units).
   */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** Returns the current odometry pose. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Resets the current odometry pose. */
  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  /** Adds a new timestamped vision measurement. */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /** Returns the maximum linear speed in meters per sec. */
  public double getMaxLinearSpeedMetersPerSec() {
    return constantsWrapper.kSpeedAt12Volts.in(MetersPerSecond);
  }

  /** Returns the maximum angular speed in radians per sec. */
  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / constantsWrapper.getDriveBaseRadius();
  }

  public double getDriveSupplyCurrentAmps() {
    double total = 0.0;
    for (Module module : modules) {
      total += Math.abs(module.getDriveSupplyAmps());
    }
    return total;
  }

  public double getTurnSupplyCurrentAmps() {
    double total = 0.0;
    for (Module module : modules) {
      total += Math.abs(module.getTurnSupplyAmps());
    }
    return total;
  }

  @AutoLogOutput(key = "AdaptiveLimits/DriveLimit")
  public double getAdaptiveDriveLimit() {
    return adaptiveDriveLimit;
  }

  @AutoLogOutput(key = "AdaptiveLimits/TurnLimit")
  public double getAdaptiveTurnLimit() {
    return adaptiveTurnLimit;
  }

  private void updateAdaptiveCurrentLimits() {
    double other = 0.0;
    if (RobotState.getIntake() != null) other += Math.abs(RobotState.getIntake().getSupplyCurrentAmps());
    if (RobotState.getIntakeArm() != null) other += Math.abs(RobotState.getIntakeArm().getSupplyCurrentAmps());
    if (RobotState.getSpindexer() != null) other += Math.abs(RobotState.getSpindexer().getSupplyCurrentAmps());
    if (RobotState.getFeeder() != null) other += Math.abs(RobotState.getFeeder().getSupplyCurrentAmps());
    if (RobotState.getTurret() != null) other += Math.abs(RobotState.getTurret().getSupplyCurrentAmps());
    if (RobotState.getHood() != null) other += Math.abs(RobotState.getHood().getSupplyCurrentAmps());
    if (RobotState.getFlywheel() != null) other += Math.abs(RobotState.getFlywheel().getSupplyCurrentAmps());

    other += Math.abs(RobotController.getInputCurrent()) + 1.0;

    currentLimiter.update(other, getDriveSupplyCurrentAmps(), getTurnSupplyCurrentAmps());
    adaptiveDriveLimit = currentLimiter.getDriveLimit();
    adaptiveTurnLimit = currentLimiter.getTurnLimit();
    for (Module module : modules) {
      module.setSupplyLimits(adaptiveDriveLimit, adaptiveTurnLimit);
    }
  }

  /** Returns an array of module translations. */
  public static Translation2d[] getModuleTranslations() {
    return new Translation2d[] {
        new Translation2d(constantsWrapper.FrontLeft.LocationX, constantsWrapper.FrontLeft.LocationY),
        new Translation2d(
            constantsWrapper.FrontRight.LocationX, constantsWrapper.FrontRight.LocationY),
        new Translation2d(constantsWrapper.BackLeft.LocationX, constantsWrapper.BackLeft.LocationY),
        new Translation2d(constantsWrapper.BackRight.LocationX, constantsWrapper.BackRight.LocationY)
    };
  }
}
