package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.FieldConstants;
import frc.robot.RobotState;
import frc.robot.PhysicalConstants;

public class ShootWhileMove {

  public static class ShootWhileMoveOutputs {
    public double flywheelRPM = 0.0;
    public double turretPositionDegrees = 0.0;
    public double hoodPositionDegrees = 0.0;

    public double shotTime = 0.0;
    public double distToHub = 0.0;
    public boolean isPossible = false;
  }

  private static final double MOTOR_TO_FLYWHEEL_RATIO = 1.0;

  private static final double NEMESIS_PHASE_DELAY_SECONDS = 0.03;
  private static final int NEMESIS_LOOKAHEAD_ITERATIONS = 20;

  private static final InterpolatingTreeMap<Double, Rotation2d> hoodAngleMap = new InterpolatingTreeMap<>(
      InverseInterpolator.forDouble(), Rotation2d::interpolate);

  private static final InterpolatingDoubleTreeMap flywheelSpeedMap = new InterpolatingDoubleTreeMap();

  private static final InterpolatingDoubleTreeMap timeOfFlightMap = new InterpolatingDoubleTreeMap();

  // Passing shot maps (fixed 41° hood angle)
  private static final double PASSING_HOOD_ANGLE_DEG = 41.0;
  private static final InterpolatingDoubleTreeMap passingFlywheelSpeedMap = new InterpolatingDoubleTreeMap();
  private static final InterpolatingDoubleTreeMap passingTimeOfFlightMap = new InterpolatingDoubleTreeMap();

  static {
    // Calibration data: distance is hub-center to robot-center (inches) + 7" turret
    // offset, converted to meters
    // Hood angle in degrees, flywheel speed in RPM
    hoodAngleMap.put(1.4669, Rotation2d.fromDegrees(15.1));
    hoodAngleMap.put(1.7717, Rotation2d.fromDegrees(16.0));
    hoodAngleMap.put(2.0765, Rotation2d.fromDegrees(19.0));
    hoodAngleMap.put(2.3813, Rotation2d.fromDegrees(20.0));
    hoodAngleMap.put(2.6861, Rotation2d.fromDegrees(21.0));
    hoodAngleMap.put(2.9909, Rotation2d.fromDegrees(22.0));
    hoodAngleMap.put(3.2957, Rotation2d.fromDegrees(26.0));
    hoodAngleMap.put(3.6005, Rotation2d.fromDegrees(28.5));
    hoodAngleMap.put(3.9053, Rotation2d.fromDegrees(30.0));
    hoodAngleMap.put(4.2101, Rotation2d.fromDegrees(31.0));
    hoodAngleMap.put(4.5149, Rotation2d.fromDegrees(33.0));
    hoodAngleMap.put(4.8197, Rotation2d.fromDegrees(35.5));
    hoodAngleMap.put(5.1245, Rotation2d.fromDegrees(35.0));
    hoodAngleMap.put(5.4293, Rotation2d.fromDegrees(34.0));
    hoodAngleMap.put(5.7341, Rotation2d.fromDegrees(33.0));
    hoodAngleMap.put(6.6485, Rotation2d.fromDegrees(38.5));

    flywheelSpeedMap.put(1.4669, 1260.0);
    flywheelSpeedMap.put(1.7717, 1310.0);
    flywheelSpeedMap.put(2.0765, 1310.0);
    flywheelSpeedMap.put(2.3813, 1360.0);
    flywheelSpeedMap.put(2.6861, 1415.0);
    flywheelSpeedMap.put(2.9909, 1460.0);
    flywheelSpeedMap.put(3.2957, 1480.0);
    flywheelSpeedMap.put(3.6005, 1500.0);
    flywheelSpeedMap.put(3.9053, 1520.0);
    flywheelSpeedMap.put(4.2101, 1560.0);
    flywheelSpeedMap.put(4.5149, 1630.0);
    flywheelSpeedMap.put(4.8197, 1680.0);
    flywheelSpeedMap.put(5.1245, 1755.0);
    flywheelSpeedMap.put(5.4293, 1800.0);
    flywheelSpeedMap.put(5.7341, 1850.0);
    flywheelSpeedMap.put(6.6485, 1975.0);

    timeOfFlightMap.put(1.365, 0.856);
    timeOfFlightMap.put(2.327, 0.88);
    timeOfFlightMap.put(2.887, 0.985);
    timeOfFlightMap.put(4.193, 0.99);
    timeOfFlightMap.put(4.23, 1.023);

    // Passing shot data
    passingFlywheelSpeedMap.put(2.540, 1000.0);
    passingFlywheelSpeedMap.put(3.454, 1200.0);
    passingFlywheelSpeedMap.put(4.267, 1400.0);
    passingFlywheelSpeedMap.put(5.182, 1600.0);
    passingFlywheelSpeedMap.put(6.401, 1800.0);
    passingFlywheelSpeedMap.put(7.010, 2000.0);
    passingFlywheelSpeedMap.put(10.058, 3000.0);

    passingTimeOfFlightMap.put(2.540, 0.85);
    passingTimeOfFlightMap.put(3.454, 0.92);
    passingTimeOfFlightMap.put(4.267, 1.00);
    passingTimeOfFlightMap.put(5.182, 1.10);
    passingTimeOfFlightMap.put(6.401, 1.25);
    passingTimeOfFlightMap.put(7.010, 1.35);
    passingTimeOfFlightMap.put(10.058, 1.80);
  }

  public static ShootWhileMoveOutputs updateOutputs() {
    Pose2d estimatedPose = (RobotBase.isSimulation() || RobotState.getLocalization().getQuestNavIO() == null || RobotState.getLocalization().getQuestNavIO().isQuestInvalid() || !RobotState.getLocalization().getQuestNavIO().isConnected())? RobotState.getDrive().getPose() : RobotState.getLocalization().getQuestNavIO().getRobotPose();
    ChassisSpeeds robotRelativeVelocity = RobotState.getDrive().getChassisSpeeds();
    RobotState.ShootTarget target = RobotState.getShootTarget();
    if (target == RobotState.ShootTarget.PASSING_DEPOT) {
      return shootAtPose(getDepotTarget(), estimatedPose, robotRelativeVelocity);
    } else if (target == RobotState.ShootTarget.PASSING_OUTPOST) {
      return shootAtPose(getOutpostTarget(), estimatedPose, robotRelativeVelocity);
    } else if (target == RobotState.ShootTarget.ALLEY_OOP) {
      return shootAtPose(FieldConstants.BLUE_ALLEY_OOP, estimatedPose, robotRelativeVelocity);
    } else {
      return calculateNemesis(estimatedPose, robotRelativeVelocity);
    }
  }

  public static ShootWhileMoveOutputs calculateNemesis(Pose2d estimatedPose, ChassisSpeeds robotRelativeVelocity) {
    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();

    estimatedPose = estimatedPose.exp(new Twist2d(robotRelativeVelocity.vxMetersPerSecond * NEMESIS_PHASE_DELAY_SECONDS,
        robotRelativeVelocity.vyMetersPerSecond * NEMESIS_PHASE_DELAY_SECONDS,
        robotRelativeVelocity.omegaRadiansPerSecond * NEMESIS_PHASE_DELAY_SECONDS));

    Translation2d target = getHubTarget();

    Translation2d robotToTurret = PhysicalConstants.ROBOT_TO_TURRET;

    Translation2d turretPosition = estimatedPose.getTranslation()
        .plus(robotToTurret.rotateBy(estimatedPose.getRotation()));

    double turretToTargetDistance = target.getDistance(turretPosition);

    Rotation2d robotAngle = RobotState.getDrive().getRotation();

    ChassisSpeeds turretRelativeVelocity = new ChassisSpeeds(
        robotRelativeVelocity.vxMetersPerSecond - robotRelativeVelocity.omegaRadiansPerSecond * robotToTurret.getY(),
        robotRelativeVelocity.vyMetersPerSecond + robotRelativeVelocity.omegaRadiansPerSecond * robotToTurret.getX(),
        robotRelativeVelocity.omegaRadiansPerSecond);

    ChassisSpeeds fieldRelativeTurretVelocity = ChassisSpeeds.fromRobotRelativeSpeeds(
        turretRelativeVelocity, robotAngle);

    double lookaheadDistance = turretToTargetDistance;
    Translation2d lookaheadTurretPosition = turretPosition;

    for (int i = 0; i < NEMESIS_LOOKAHEAD_ITERATIONS; i++) {
      double tof = timeOfFlightMap.get(lookaheadDistance);
      double offsetX = fieldRelativeTurretVelocity.vxMetersPerSecond * tof;
      double offsetY = fieldRelativeTurretVelocity.vyMetersPerSecond * tof;
      lookaheadTurretPosition = turretPosition.plus(new Translation2d(offsetX, offsetY));
      lookaheadDistance = target.getDistance(lookaheadTurretPosition);
    }

    outputs.hoodPositionDegrees = hoodAngleMap.get(lookaheadDistance).getDegrees();
    outputs.flywheelRPM = flywheelSpeedMap.get(lookaheadDistance) * (MOTOR_TO_FLYWHEEL_RATIO);

    Translation2d robotLookaheadPosition = estimatedPose.getTranslation()
        .plus(new Translation2d(
            fieldRelativeTurretVelocity.vxMetersPerSecond * timeOfFlightMap.get(lookaheadDistance),
            fieldRelativeTurretVelocity.vyMetersPerSecond * timeOfFlightMap.get(lookaheadDistance)));

    Rotation2d fieldAngleToTarget = target.minus(robotLookaheadPosition).getAngle();

    Rotation2d crossTrackOffsetAngle = new Rotation2d(Math.asin(
        Math.max(-1.0, Math.min(1.0, robotToTurret.getY() / lookaheadDistance))));
    double rawTurretDeg = fieldAngleToTarget.plus(crossTrackOffsetAngle).getDegrees();
    outputs.turretPositionDegrees = ((rawTurretDeg % 360) + 360) % 360;

    outputs.isPossible = true;
    outputs.distToHub = turretToTargetDistance;

    outputs.shotTime = timeOfFlightMap.get(lookaheadDistance);

    return outputs;
  }

  public static ShootWhileMoveOutputs shootAtPose(Pose2d targetPose, Pose2d estimatedPose, ChassisSpeeds robotRelativeVelocity) {
    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();

    estimatedPose = estimatedPose.exp(
        new Twist2d(robotRelativeVelocity.vxMetersPerSecond * NEMESIS_PHASE_DELAY_SECONDS,
            robotRelativeVelocity.vyMetersPerSecond * NEMESIS_PHASE_DELAY_SECONDS,
            robotRelativeVelocity.omegaRadiansPerSecond * NEMESIS_PHASE_DELAY_SECONDS));

    Translation2d target = targetPose.getTranslation();

    Translation2d robotToTurret = PhysicalConstants.ROBOT_TO_TURRET;

    Translation2d turretPosition = estimatedPose.getTranslation()
        .plus(robotToTurret.rotateBy(estimatedPose.getRotation()));

    double turretToTargetDistance = target.getDistance(turretPosition);

    Rotation2d robotAngle = (RobotBase.isSimulation() || RobotState.getLocalization().getQuestNavIO() == null)? RobotState.getDrive().getPose().getRotation() : RobotState.getLocalization().getQuestNavIO().getRobotPose().getRotation();
    ChassisSpeeds turretRelativeVelocity = new ChassisSpeeds(
        robotRelativeVelocity.vxMetersPerSecond - robotRelativeVelocity.omegaRadiansPerSecond * robotToTurret.getY(),
        robotRelativeVelocity.vyMetersPerSecond + robotRelativeVelocity.omegaRadiansPerSecond * robotToTurret.getX(),
        robotRelativeVelocity.omegaRadiansPerSecond);

    ChassisSpeeds fieldRelativeTurretVelocity = ChassisSpeeds.fromRobotRelativeSpeeds(turretRelativeVelocity,
        robotAngle);

    double lookaheadDistance = turretToTargetDistance;
    Translation2d lookaheadTurretPosition = turretPosition;

    for (int i = 0; i < NEMESIS_LOOKAHEAD_ITERATIONS; i++) {
      double tof = passingTimeOfFlightMap.get(lookaheadDistance);
      double offsetX = fieldRelativeTurretVelocity.vxMetersPerSecond * tof;
      double offsetY = fieldRelativeTurretVelocity.vyMetersPerSecond * tof;
      lookaheadTurretPosition = turretPosition.plus(new Translation2d(offsetX, offsetY));
      lookaheadDistance = target.getDistance(lookaheadTurretPosition);
    }

    outputs.hoodPositionDegrees = PASSING_HOOD_ANGLE_DEG;
    outputs.flywheelRPM = passingFlywheelSpeedMap.get(lookaheadDistance) * (MOTOR_TO_FLYWHEEL_RATIO);

    Translation2d robotLookaheadPosition = estimatedPose.getTranslation()
        .plus(new Translation2d(
            fieldRelativeTurretVelocity.vxMetersPerSecond * passingTimeOfFlightMap.get(lookaheadDistance),
            fieldRelativeTurretVelocity.vyMetersPerSecond * passingTimeOfFlightMap.get(lookaheadDistance)));

    Rotation2d fieldAngleToTarget = target.minus(robotLookaheadPosition).getAngle();

    Rotation2d crossTrackOffsetAngle = new Rotation2d(
        Math.asin(Math.max(-1.0, Math.min(1.0, robotToTurret.getY() / lookaheadDistance))));
    double rawTurretDeg = fieldAngleToTarget.plus(crossTrackOffsetAngle).getDegrees();
    outputs.turretPositionDegrees = ((rawTurretDeg % 360) + 360) % 360;

    outputs.isPossible = true;
    outputs.distToHub = turretToTargetDistance;

    outputs.shotTime = passingTimeOfFlightMap.get(lookaheadDistance);

    return outputs;
  }

  private static Translation2d getHubTarget() {
    boolean isRed = DriverStation.getAlliance().isPresent()
        && DriverStation.getAlliance().get() == Alliance.Red;
    if (isRed) {
      return new Translation2d(FieldConstants.Red.HUB_CENTER_X, FieldConstants.Red.HUB_CENTER_Y);
    } else {
      return new Translation2d(FieldConstants.Blue.HUB_CENTER_X, FieldConstants.Blue.HUB_CENTER_Y);
    }
  }

  private static Pose2d getDepotTarget() {
    boolean isRed = DriverStation.getAlliance().isPresent()
        && DriverStation.getAlliance().get() == Alliance.Red;
    if (isRed) {
      return new Pose2d(FieldConstants.Red.DEPOT_X, FieldConstants.Red.DEPOT_Y, new Rotation2d());
    } else {
      return new Pose2d(FieldConstants.Blue.DEPOT_X, FieldConstants.Blue.DEPOT_Y, new Rotation2d());
    }
  }

  private static Pose2d getOutpostTarget() {
    boolean isRed = DriverStation.getAlliance().isPresent()
        && DriverStation.getAlliance().get() == Alliance.Red;
    if (isRed) {
      return new Pose2d(FieldConstants.Blue.HUB_CENTER_X, FieldConstants.Blue.HUB_CENTER_Y, new Rotation2d());
    } else {
      return new Pose2d(FieldConstants.Red.HUB_CENTER_X, FieldConstants.Red.HUB_CENTER_Y, new Rotation2d());
    }
  }
}