package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.FieldConstants;
import frc.robot.PhysicalConstants;
import frc.robot.RobotState;
import frc.robot.subsystems.localization.Localization;

public class ShootWhileMove {

  public static class ShootWhileMoveOutputs {
    public double flywheelRPM = 0.0;
    public double turretPositionDegrees = 0.0;
    public double turretVelocityDegreesPerSec = 0.0;
    public double hoodPositionDegrees = 0.0;

    public double shotTime = 0.0;
    public double distToHub = 0.0;
    public boolean isPossible = false;
  }

  private static final double MOTOR_TO_FLYWHEEL_RATIO = 1.0;

  private static final double NEMESIS_PHASE_DELAY_SECONDS = 0.03;
  private static final int NEMESIS_LOOKAHEAD_ITERATIONS = 20;

  // β = ρ C_d A / (2m) (m⁻¹); used in lateral displacement (1/β) ln(1 + β|v|t).
  private static final double AIR_DENSITY_KG_PER_M3 = 1.225;
  private static final double BALL_DRAG_COEFFICIENT = 0.63;
  private static final double BALL_CROSS_SECTION_M2 = 0.0177;
  private static final double BALL_MASS_KG = 0.215;
  private static final double BALL_DRAG_LATERAL_BETA_PER_M =
      (AIR_DENSITY_KG_PER_M3 * BALL_DRAG_COEFFICIENT * BALL_CROSS_SECTION_M2) / (2.0 * BALL_MASS_KG);

  private static final double TURRET_ROTATION_OFFSET = 3;

  private static final InterpolatingTreeMap<Double, Rotation2d> hoodAngleMap = new InterpolatingTreeMap<>(
      InverseInterpolator.forDouble(), Rotation2d::interpolate);

  private static final InterpolatingDoubleTreeMap flywheelSpeedMap = new InterpolatingDoubleTreeMap();

  private static final InterpolatingDoubleTreeMap timeOfFlightMap = new InterpolatingDoubleTreeMap();

  // Passing shot maps (fixed 41° hood angle)
  private static final double PASSING_HOOD_ANGLE_DEG = 38.0;
  private static final InterpolatingDoubleTreeMap passingFlywheelSpeedMap = new InterpolatingDoubleTreeMap();
  private static final InterpolatingDoubleTreeMap passingTimeOfFlightMap = new InterpolatingDoubleTreeMap();

  static {
    // Calibration data: distance is hub-center to robot-center (inches) + 7" turret
    // offset, converted to meters
    // Hood angle in degrees, flywheel speed in RPM
    hoodAngleMap.put(1.4718244, Rotation2d.fromDegrees(15.1));
    hoodAngleMap.put(1.7935466, Rotation2d.fromDegrees(16.0));
    hoodAngleMap.put(2.0749384, Rotation2d.fromDegrees(17.0));
    hoodAngleMap.put(2.3850090, Rotation2d.fromDegrees(18.0));
    hoodAngleMap.put(2.6661523, Rotation2d.fromDegrees(19.0));
    hoodAngleMap.put(2.9995008, Rotation2d.fromDegrees(21.0));
    hoodAngleMap.put(3.2962463, Rotation2d.fromDegrees(24.0));
    hoodAngleMap.put(3.5855331, Rotation2d.fromDegrees(27.0));
    hoodAngleMap.put(3.8819366, Rotation2d.fromDegrees(30.0));
    hoodAngleMap.put(4.1760092, Rotation2d.fromDegrees(32.0));
    hoodAngleMap.put(4.4695036, Rotation2d.fromDegrees(34.0));
    hoodAngleMap.put(4.7940864, Rotation2d.fromDegrees(36.0));
    hoodAngleMap.put(5.0800071, Rotation2d.fromDegrees(38.0));
    hoodAngleMap.put(5.3869278, Rotation2d.fromDegrees(40.0));
    hoodAngleMap.put(5.6727242, Rotation2d.fromDegrees(40.0));
    hoodAngleMap.put(5.9751710, Rotation2d.fromDegrees(40.5));
    hoodAngleMap.put(6.3015248, Rotation2d.fromDegrees(40.5));
    hoodAngleMap.put(6.6016039, Rotation2d.fromDegrees(41.0));
    hoodAngleMap.put(6.8905955, Rotation2d.fromDegrees(41.0));
    hoodAngleMap.put(7.1685952, Rotation2d.fromDegrees(41.0));
    hoodAngleMap.put(7.4845547, Rotation2d.fromDegrees(41.5));
    hoodAngleMap.put(7.7727586, Rotation2d.fromDegrees(41.5));
    hoodAngleMap.put(8.1080494, Rotation2d.fromDegrees(41.5));
    hoodAngleMap.put(8.3209159, Rotation2d.fromDegrees(41.5));

    flywheelSpeedMap.put(1.4718244, 1230.0);
    flywheelSpeedMap.put(1.7935466, 1280.0);
    flywheelSpeedMap.put(2.0749384, 1375.0);
    flywheelSpeedMap.put(2.3850090, 1420.0);
    flywheelSpeedMap.put(2.6661523, 1455.0);
    flywheelSpeedMap.put(2.9995008, 1530.0);
    flywheelSpeedMap.put(3.2962463, 1560.0);
    flywheelSpeedMap.put(3.5855331, 1590.0);
    flywheelSpeedMap.put(3.8819366, 1630.0);
    flywheelSpeedMap.put(4.1760092, 1730.0);
    flywheelSpeedMap.put(4.4695036, 1760.0);
    flywheelSpeedMap.put(4.7940864, 1780.0);
    flywheelSpeedMap.put(5.0800071, 1820.0);
    flywheelSpeedMap.put(5.3869278, 1875.0);
    flywheelSpeedMap.put(5.6727242, 1905.0);
    flywheelSpeedMap.put(5.9751710, 1950.0);
    flywheelSpeedMap.put(6.3015248, 2000.0);
    flywheelSpeedMap.put(6.6016039, 2045.0);
    flywheelSpeedMap.put(6.8905955, 2085.0);
    flywheelSpeedMap.put(7.1685952, 2130.0);
    flywheelSpeedMap.put(7.4845547, 2200.0);
    flywheelSpeedMap.put(7.7727586, 2265.0);
    flywheelSpeedMap.put(8.1080494, 2325.0);
    flywheelSpeedMap.put(8.3209159, 2355.0);

    timeOfFlightMap.put(1.4718244, 0.85333333);
    timeOfFlightMap.put(2.3850090, 1.0);
    timeOfFlightMap.put(3.2962463, 1.12);
    timeOfFlightMap.put(4.1760092, 1.21);
    timeOfFlightMap.put(5.0800071, 1.26333333);
    timeOfFlightMap.put(5.9751710, 1.38);
    timeOfFlightMap.put(7.7727586, 1.40);
    timeOfFlightMap.put(8.1080494, 1.41);
    timeOfFlightMap.put(8.3209159, 1.42);

    // Passing shot data
    passingFlywheelSpeedMap.put(2.540, 1000.0);
    passingFlywheelSpeedMap.put(3.454, 1200.0);
    passingFlywheelSpeedMap.put(4.267, 1400.0);
    passingFlywheelSpeedMap.put(5.182, 1600.0);
    passingFlywheelSpeedMap.put(6.401, 1800.0);
    passingFlywheelSpeedMap.put(7.010, 2000.0);
    passingFlywheelSpeedMap.put(10.058, 3000.0);
    passingFlywheelSpeedMap.put(13.0, 3600.0);

    passingTimeOfFlightMap.put(2.540, 0.85);
    passingTimeOfFlightMap.put(3.454, 0.92);
    passingTimeOfFlightMap.put(4.267, 1.00);
    passingTimeOfFlightMap.put(5.182, 1.10);
    passingTimeOfFlightMap.put(6.401, 1.25);
    passingTimeOfFlightMap.put(7.010, 1.35);
    passingTimeOfFlightMap.put(10.058, 1.80);
    passingTimeOfFlightMap.put(13.0, 2.1);
  }

  public static ShootWhileMoveOutputs updateOutputs() {
    Pose2d estimatedPose = Localization.getEstimatedPose();
    ChassisSpeeds robotRelativeVelocity = RobotState.getDrive().getChassisSpeeds();
    RobotState.ShootTarget target = RobotState.getShootTarget();
    final Pose2d targetPose;
    ShootWhileMoveOutputs outputs;
    if (target == RobotState.ShootTarget.PASSING_DEPOT) {
      targetPose = getDepotTarget();
      outputs = shootAtPose(targetPose, estimatedPose, robotRelativeVelocity);
    } else if (target == RobotState.ShootTarget.PASSING_OUTPOST) {
      targetPose = getOutpostTarget();
      outputs = shootAtPose(targetPose, estimatedPose, robotRelativeVelocity);
    } else {
      targetPose = new Pose2d(getHubTarget(), new Rotation2d());
      outputs = shootAtHub(targetPose, estimatedPose, robotRelativeVelocity);
    }
    return outputs;
  }

  private static double computeFieldTrackingVelocityDegreesPerSec(
      Pose2d targetPose, Translation2d lookaheadTurretPosition, ChassisSpeeds fieldRelativeTurretVelocity) {
    Translation2d target = targetPose.getTranslation();

    Translation2d turretToTarget = target.minus(lookaheadTurretPosition);
    double turretToTargetDistSq = turretToTarget.getNorm() * turretToTarget.getNorm();
    if (turretToTargetDistSq < 1e-8) {
      return 0.0;
    }

    double omegaFieldRadPerSec =
        (turretToTarget.getY() * fieldRelativeTurretVelocity.vxMetersPerSecond - turretToTarget.getX() * fieldRelativeTurretVelocity.vyMetersPerSecond) / turretToTargetDistSq;
    double omegaTurretRobotRadPerSec = omegaFieldRadPerSec - fieldRelativeTurretVelocity.omegaRadiansPerSecond;
    return Units.radiansToDegrees(omegaTurretRobotRadPerSec);
  }

  public static ShootWhileMoveOutputs shootAtHub(
      Pose2d hubTarget, Pose2d estimatedPose, ChassisSpeeds robotRelativeVelocity) {
    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();

    estimatedPose = estimatedPose.exp(new Twist2d(robotRelativeVelocity.vxMetersPerSecond * NEMESIS_PHASE_DELAY_SECONDS,
        robotRelativeVelocity.vyMetersPerSecond * NEMESIS_PHASE_DELAY_SECONDS,
        robotRelativeVelocity.omegaRadiansPerSecond * NEMESIS_PHASE_DELAY_SECONDS));

    Translation2d target = hubTarget.getTranslation();

    Translation2d robotToTurret = PhysicalConstants.ROBOT_TO_TURRET;

    Translation2d turretPosition = estimatedPose.getTranslation()
        .plus(robotToTurret.rotateBy(estimatedPose.getRotation()));

    double turretToTargetDistance = target.getDistance(turretPosition);

    Rotation2d robotAngle = estimatedPose.getRotation();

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
      Translation2d offset = lookaheadDisplacementForMovingShooter(
          fieldRelativeTurretVelocity.vxMetersPerSecond,
          fieldRelativeTurretVelocity.vyMetersPerSecond,
          lookaheadTurretPosition,
          target,
          tof,
          BALL_DRAG_LATERAL_BETA_PER_M);
      lookaheadTurretPosition = turretPosition.plus(offset);
      lookaheadDistance = target.getDistance(lookaheadTurretPosition);
    }

    outputs.hoodPositionDegrees = hoodAngleMap.get(lookaheadDistance).getDegrees();
    outputs.flywheelRPM = flywheelSpeedMap.get(lookaheadDistance) * (MOTOR_TO_FLYWHEEL_RATIO);

    Rotation2d fieldAngleToTarget = target.minus(lookaheadTurretPosition).getAngle();
    double rawTurretDeg = fieldAngleToTarget.getDegrees() - TURRET_ROTATION_OFFSET;
    outputs.turretPositionDegrees = ((rawTurretDeg % 360) + 360) % 360;
    outputs.turretVelocityDegreesPerSec = computeFieldTrackingVelocityDegreesPerSec(
        hubTarget, lookaheadTurretPosition, fieldRelativeTurretVelocity);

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

    Rotation2d robotAngle = estimatedPose.getRotation();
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
      Translation2d offset = lookaheadDisplacementForMovingShooter(
          fieldRelativeTurretVelocity.vxMetersPerSecond,
          fieldRelativeTurretVelocity.vyMetersPerSecond,
          lookaheadTurretPosition,
          target,
          tof,
          BALL_DRAG_LATERAL_BETA_PER_M);
      lookaheadTurretPosition = turretPosition.plus(offset);
      lookaheadDistance = target.getDistance(lookaheadTurretPosition);
    }

    outputs.hoodPositionDegrees = PASSING_HOOD_ANGLE_DEG;
    outputs.flywheelRPM = passingFlywheelSpeedMap.get(lookaheadDistance) * (MOTOR_TO_FLYWHEEL_RATIO);

    Rotation2d fieldAngleToTarget = target.minus(lookaheadTurretPosition).getAngle();
    double rawTurretDeg = fieldAngleToTarget.getDegrees();
    outputs.turretPositionDegrees = ((rawTurretDeg % 360) + 360) % 360;
    outputs.turretVelocityDegreesPerSec = computeFieldTrackingVelocityDegreesPerSec(
        targetPose, lookaheadTurretPosition, fieldRelativeTurretVelocity);

    outputs.isPossible = true;
    outputs.distToHub = turretToTargetDistance;

    outputs.shotTime = passingTimeOfFlightMap.get(lookaheadDistance);

    return outputs;
  }

  private static Translation2d lookaheadDisplacementForMovingShooter(
      double vx,
      double vy,
      Translation2d lookaheadTurretPosition,
      Translation2d target,
      double timeOfFlight,
      double beta) {
    Translation2d toTarget = target.minus(lookaheadTurretPosition);
    double dist = toTarget.getNorm();
    if (dist < 1e-6) {
      return new Translation2d(vx * timeOfFlight, vy * timeOfFlight);
    }
    Translation2d uRadial = toTarget.div(dist);
    Translation2d uLateral = new Translation2d(-uRadial.getY(), uRadial.getX());
    double vRadial = vx * uRadial.getX() + vy * uRadial.getY();
    double vLateral = vx * uLateral.getX() + vy * uLateral.getY();
    double dRadial = vRadial * timeOfFlight;
    double absLateral = Math.abs(vLateral);
    double dLateralMag = (1.0 / beta) * Math.log(1.0 + beta * absLateral * timeOfFlight);
    double dLateral = Math.signum(vLateral) * dLateralMag;
    return uRadial.times(dRadial).plus(uLateral.times(dLateral));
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
      return new Pose2d(FieldConstants.Red.OUTPOST_X, FieldConstants.Red.OUTPOST_Y, new Rotation2d());
    } else {
      return new Pose2d(FieldConstants.Blue.OUTPOST_X, FieldConstants.Blue.OUTPOST_Y, new Rotation2d());
    }
  }
}
