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
import frc.robot.FieldConstants;
import frc.robot.RobotState;

public class ShootWhileMove {
  public static class ShootWhileMoveOutputs {
    public double flywheelRPM = 0.0;
    public double turretPositionDegrees = 0.0;
    public double hoodPositionDegrees = 0.0;
  }

  private static final double PHASE_DELAY_SECONDS = 0.03;

  private static final int LOOKAHEAD_ITERATIONS = 20;
  // TODO: Retune these values

  private static final InterpolatingTreeMap<Double, Rotation2d> hoodAngleMap = new InterpolatingTreeMap<>(
      InverseInterpolator.forDouble(), Rotation2d::interpolate);

  private static final InterpolatingDoubleTreeMap flywheelSpeedMap = new InterpolatingDoubleTreeMap();

  private static final InterpolatingDoubleTreeMap timeOfFlightMap = new InterpolatingDoubleTreeMap();

  static {
    // Hood angle vs distance (degrees)
    hoodAngleMap.put(0.96, Rotation2d.fromDegrees(10.0));
    hoodAngleMap.put(1.16, Rotation2d.fromDegrees(12.0));
    hoodAngleMap.put(1.58, Rotation2d.fromDegrees(14.0));
    hoodAngleMap.put(2.07, Rotation2d.fromDegrees(18.5));
    hoodAngleMap.put(2.37, Rotation2d.fromDegrees(22.0));
    hoodAngleMap.put(2.47, Rotation2d.fromDegrees(23.0));
    hoodAngleMap.put(2.70, Rotation2d.fromDegrees(24.0));
    hoodAngleMap.put(2.94, Rotation2d.fromDegrees(25.0));
    hoodAngleMap.put(3.48, Rotation2d.fromDegrees(27.0));
    hoodAngleMap.put(3.92, Rotation2d.fromDegrees(32.0));
    hoodAngleMap.put(4.35, Rotation2d.fromDegrees(34.0));
    hoodAngleMap.put(4.84, Rotation2d.fromDegrees(38.0));

    // Flywheel speed vs distance (RPM)
    flywheelSpeedMap.put(0.96, 150.0);
    flywheelSpeedMap.put(1.16, 155.0);
    flywheelSpeedMap.put(1.58, 160.0);
    flywheelSpeedMap.put(2.07, 165.0);
    flywheelSpeedMap.put(2.37, 170.0);
    flywheelSpeedMap.put(2.47, 170.0);
    flywheelSpeedMap.put(2.70, 170.0);
    flywheelSpeedMap.put(2.94, 175.0);
    flywheelSpeedMap.put(3.48, 175.0);
    flywheelSpeedMap.put(3.92, 180.0);
    flywheelSpeedMap.put(4.35, 185.0);
    flywheelSpeedMap.put(4.84, 190.0);

    // Time of flight vs distance (seconds)
    timeOfFlightMap.put(1.38, 0.90);
    timeOfFlightMap.put(1.88, 1.09);
    timeOfFlightMap.put(3.15, 1.11);
    timeOfFlightMap.put(4.55, 1.12);
    timeOfFlightMap.put(5.68, 1.16);
  }

  public static ShootWhileMoveOutputs updateOutputs() {
    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();

    Pose2d estimatedPose = RobotState.getDrive().getPose();
    ChassisSpeeds robotRelativeVelocity = RobotState.getDrive().getChassisSpeeds();

    estimatedPose = estimatedPose.exp(
        new Twist2d(
            robotRelativeVelocity.vxMetersPerSecond * PHASE_DELAY_SECONDS,
            robotRelativeVelocity.vyMetersPerSecond * PHASE_DELAY_SECONDS,
            robotRelativeVelocity.omegaRadiansPerSecond * PHASE_DELAY_SECONDS));

    Translation2d target = getHubTarget();

    Translation2d robotToTurret = frc.robot.PhysicalConstants.ROBOT_TO_TURRET;

    Translation2d turretPosition = estimatedPose.getTranslation()
        .plus(robotToTurret.rotateBy(estimatedPose.getRotation()));

    double turretToTargetDistance = target.getDistance(turretPosition);

    Rotation2d robotAngle = RobotState.getDrive().getRotation();

    ChassisSpeeds turretRelativeVelocity = new ChassisSpeeds(
        robotRelativeVelocity.vxMetersPerSecond
            + robotRelativeVelocity.omegaRadiansPerSecond * robotToTurret.getY(),
        robotRelativeVelocity.vyMetersPerSecond
            - robotRelativeVelocity.omegaRadiansPerSecond * robotToTurret.getX(),
        robotRelativeVelocity.omegaRadiansPerSecond);

    ChassisSpeeds fieldRelativeTurretVelocity = ChassisSpeeds.fromRobotRelativeSpeeds(
        turretRelativeVelocity, robotAngle);

    double lookaheadDistance = turretToTargetDistance;
    Translation2d lookaheadTurretPosition = turretPosition;

    for (int i = 0; i < LOOKAHEAD_ITERATIONS; i++) {
      double tof = timeOfFlightMap.get(lookaheadDistance);
      double offsetX = fieldRelativeTurretVelocity.vxMetersPerSecond * tof;
      double offsetY = fieldRelativeTurretVelocity.vyMetersPerSecond * tof;
      lookaheadTurretPosition = turretPosition.plus(new Translation2d(offsetX, offsetY));
      lookaheadDistance = target.getDistance(lookaheadTurretPosition);
    }

    outputs.hoodPositionDegrees = hoodAngleMap.get(lookaheadDistance).getDegrees();
    outputs.flywheelRPM = flywheelSpeedMap.get(lookaheadDistance) * (1 / 1.5);

    Translation2d robotLookaheadPosition = estimatedPose.getTranslation()
        .plus(new Translation2d(
            fieldRelativeTurretVelocity.vxMetersPerSecond * timeOfFlightMap.get(lookaheadDistance),
            fieldRelativeTurretVelocity.vyMetersPerSecond * timeOfFlightMap.get(lookaheadDistance)));

    Rotation2d fieldAngleToTarget = target.minus(robotLookaheadPosition).getAngle();

    Rotation2d crossTrackOffsetAngle = new Rotation2d(Math.asin(
        Math.max(-1.0, Math.min(1.0, robotToTurret.getY() / lookaheadDistance))));
    outputs.turretPositionDegrees = fieldAngleToTarget.plus(crossTrackOffsetAngle).getDegrees();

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
}
