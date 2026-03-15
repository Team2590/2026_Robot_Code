package frc.robot.util;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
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
import edu.wpi.first.wpilibj.Filesystem;
import frc.robot.FieldConstants;
import frc.robot.FieldConstants.Blue;
import frc.robot.FieldConstants.Red;
import frc.robot.RobotState;
import frc.robot.PhysicalConstants;

import java.io.File;
import java.io.IOException;

public class ShootWhileMove {

  public enum CalculationMethod {
    NEMESIS,
    MECHADV
  }

  public static final CalculationMethod METHOD = CalculationMethod.MECHADV;

  public static class ShootWhileMoveOutputs {
    public double flywheelRPM = 0.0;
    public double turretPositionDegrees = 0.0;
    public double hoodPositionDegrees = 0.0;

    public double shotTime = 0.0;
    public double distToHub = 0.0;
    public boolean isPossible = false;
  }

  // Field target (hub height and dimensions are alliance-independent)
  private static final double HUB_HEIGHT_M = 2.64;
  private static final double HUB_ENTRY_DIAMETER_M = 1.22;
  private static final double HUB_RADIUS = HUB_ENTRY_DIAMETER_M / 2.0;

  // Ball Physics Constants
  private static final double BALL_MASS_KG = 0.27;
  private static final double BALL_RADIUS_M = (9.5 * 0.0254) / 2.0;
  private static final double G = 9.81;
  private static final double AIR_DENSITY = 1.225;
  private static final double BALL_CROSS_SECTION = Math.PI * BALL_RADIUS_M * BALL_RADIUS_M;
  private static final double DRAG_COEF = 0.47;
  private static final double LIFT_COEF = 0.15;

  // Motor and gearing constants
  // Backspin (20T center) drives topspin (36T) via belt
  private static final double MOTOR_MAX_RPM = 6000.0;
  private static final double MOTOR_TO_FLYWHEEL_RATIO = 1.0;
  private static final double FLYWHEEL_TO_FLYWHEEL_RATIO = 36.0 / 20.0; // topspin RPM = backspin RPM * (36/20) = 1.8x

  private static final double BACKSPIN_WHEEL_RADIUS_M = (4.0 * 0.0254) / 2.0;
  private static final double TOPSPIN_WHEEL_RADIUS_M = (2.0 * 0.0254) / 2.0;

  private static final double LATENCY_S = 0.05;

  // Turret offset from robot center of rotation
  private static final double TURRET_OFFSET_FROM_CENTER_M = 7.0 * 0.0254;

  // Precomputed velocity factor
  private static final double RPM_TO_RADS = 2.0 * Math.PI / 60.0;
  private static final double V_PER_RPM_BACK = MOTOR_TO_FLYWHEEL_RATIO * BACKSPIN_WHEEL_RADIUS_M * RPM_TO_RADS;
  private static final double V_PER_RPM_TOP = MOTOR_TO_FLYWHEEL_RATIO * FLYWHEEL_TO_FLYWHEEL_RATIO
      * TOPSPIN_WHEEL_RADIUS_M * RPM_TO_RADS;
  private static final double V_FACTOR = (V_PER_RPM_BACK + V_PER_RPM_TOP) / 2.0;

  // Ideal angle curve derived from real-life calibration data
  // Maps distance (meters, hub-to-turret) to hood angle (degrees from vertical)
  private static final double[][] IDEAL_ANGLE_CURVE = {
      { 1.47, 15.1 }, { 1.77, 16.0 }, { 2.08, 19.0 }, { 2.38, 20.0 },
      { 2.69, 21.0 }, { 2.99, 22.0 }, { 3.30, 26.0 }, { 3.60, 28.5 },
      { 3.91, 30.0 }, { 4.21, 31.0 }, { 4.51, 33.0 }, { 4.82, 35.5 },
      { 5.12, 35.0 }, { 5.43, 34.0 }, { 5.73, 33.0 }, { 6.65, 38.5 }
  };

  private static class ShotLookupTable {
    private static ShotLookupTable instance;
    private double[][] speedGrid;
    private double[][] tofGrid;
    private double distMin, distMax, distStep;
    private double elevMin, elevMax, elevStep;

    public static ShotLookupTable getInstance() {
      if (instance == null) {
        instance = new ShotLookupTable();
      }
      return instance;
    }

    private ShotLookupTable() {
      try {
        File deployDir = Filesystem.getDeployDirectory();
        File jsonFile = new File(deployDir, "shot_table.json");
        ObjectMapper mapper = new ObjectMapper();
        JsonNode root = mapper.readTree(jsonFile);

        JsonNode meta = root.get("metadata");
        distMin = meta.get("distance_min").asDouble();
        distMax = meta.get("distance_max").asDouble();
        distStep = meta.get("distance_step").asDouble();
        elevMin = meta.get("elevation_min").asDouble();
        elevMax = meta.get("elevation_max").asDouble();
        elevStep = meta.get("elevation_step").asDouble();

        int nDist = (int) ((distMax - distMin) / distStep) + 2;
        int nElev = (int) ((elevMax - elevMin) / elevStep) + 2;

        speedGrid = new double[nDist][nElev];
        tofGrid = new double[nDist][nElev];

        for (int i = 0; i < nDist; i++) {
          for (int j = 0; j < nElev; j++) {
            speedGrid[i][j] = -1.0;
            tofGrid[i][j] = -1.0;
          }
        }

        JsonNode entries = root.get("entries");
        for (JsonNode entry : entries) {
          double d = entry.get("distance").asDouble();
          double e = entry.get("elevation_deg").asDouble();

          int dIdx = (int) Math.round((d - distMin) / distStep);
          int eIdx = (int) Math.round((e - elevMin) / elevStep);

          if (dIdx >= 0 && dIdx < nDist && eIdx >= 0 && eIdx < nElev) {
            speedGrid[dIdx][eIdx] = entry.get("speed").asDouble();
            tofGrid[dIdx][eIdx] = entry.get("time_of_flight").asDouble();
          }
        }
        System.out.println("Shot Lookup Table loaded successfully from " + jsonFile.getAbsolutePath());

      } catch (IOException e) {
        System.err.println("FAILED TO LOAD SHOT TABLE JSON: " + e.getMessage());
        e.printStackTrace();
      }
    }

    public double[] lookup(double distance, double elevationDeg) {
      if (distance < distMin || distance > distMax)
        return null;
      if (elevationDeg < elevMin || elevationDeg > elevMax)
        return null;

      double dFrac = (distance - distMin) / distStep;
      double eFrac = (elevationDeg - elevMin) / elevStep;

      int d0 = (int) dFrac;
      int e0 = (int) eFrac;
      int d1 = Math.min(d0 + 1, speedGrid.length - 1);
      int e1 = Math.min(e0 + 1, speedGrid[0].length - 1);

      double wd = dFrac - d0;
      double we = eFrac - e0;

      double s00 = speedGrid[d0][e0];
      double s01 = speedGrid[d0][e1];
      double s10 = speedGrid[d1][e0];
      double s11 = speedGrid[d1][e1];

      if (s00 < 0 || s01 < 0 || s10 < 0 || s11 < 0)
        return null;

      double speed = (s00 * (1 - wd) * (1 - we) +
          s10 * wd * (1 - we) +
          s01 * (1 - wd) * we +
          s11 * wd * we);

      double t00 = tofGrid[d0][e0];
      double t01 = tofGrid[d0][e1];
      double t10 = tofGrid[d1][e0];
      double t11 = tofGrid[d1][e1];

      double tof = (t00 * (1 - wd) * (1 - we) +
          t10 * wd * (1 - we) +
          t01 * (1 - wd) * we +
          t11 * wd * we);

      return new double[] { speed, tof };
    }
  }

  private static final double MECHADV_PHASE_DELAY_SECONDS = 0.03;
  private static final int MECHADV_LOOKAHEAD_ITERATIONS = 20;

  private static final InterpolatingTreeMap<Double, Rotation2d> hoodAngleMap = new InterpolatingTreeMap<>(
      InverseInterpolator.forDouble(), Rotation2d::interpolate);

  private static final InterpolatingDoubleTreeMap flywheelSpeedMap = new InterpolatingDoubleTreeMap();

  private static final InterpolatingDoubleTreeMap timeOfFlightMap = new InterpolatingDoubleTreeMap();

  // Passing shot maps (fixed 41° hood angle)
  private static final double PASSING_HOOD_ANGLE_DEG = 41.0;
  private static final InterpolatingDoubleTreeMap passingFlywheelSpeedMap = new InterpolatingDoubleTreeMap();
  private static final InterpolatingDoubleTreeMap passingTimeOfFlightMap = new InterpolatingDoubleTreeMap();

  static {
    // Calibration data: distance is hub-center to robot-center (inches) + 7" turret offset, converted to meters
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
    Pose2d estimatedPose = (RobotBase.isSimulation() || RobotState.getLocalization().getQuestNavIO() == null) ? RobotState.getDrive().getPose() : RobotState.getLocalization().getQuestNavIO().getRobotPose();
    ChassisSpeeds robotRelativeVelocity = RobotState.getDrive().getChassisSpeeds();

    if (METHOD == CalculationMethod.NEMESIS) {
      return calculateNemesis(estimatedPose, robotRelativeVelocity);
    } else {
      return calculateMechadv(estimatedPose, robotRelativeVelocity);
    }
  }

  public static ShootWhileMoveOutputs calculateMechadv(Pose2d estimatedPose, ChassisSpeeds robotRelativeVelocity) {
    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();

    estimatedPose = estimatedPose.exp(
        new Twist2d(
            robotRelativeVelocity.vxMetersPerSecond * MECHADV_PHASE_DELAY_SECONDS,
            robotRelativeVelocity.vyMetersPerSecond * MECHADV_PHASE_DELAY_SECONDS,
            robotRelativeVelocity.omegaRadiansPerSecond * MECHADV_PHASE_DELAY_SECONDS));

    Translation2d target = getHubTarget();

    Translation2d robotToTurret = PhysicalConstants.ROBOT_TO_TURRET;

    Translation2d turretPosition = estimatedPose.getTranslation()
        .plus(robotToTurret.rotateBy(estimatedPose.getRotation()));

    double turretToTargetDistance = target.getDistance(turretPosition);

    Rotation2d robotAngle = RobotState.getDrive().getRotation();

    ChassisSpeeds turretRelativeVelocity = new ChassisSpeeds(
        robotRelativeVelocity.vxMetersPerSecond
            - robotRelativeVelocity.omegaRadiansPerSecond * robotToTurret.getY(),
        robotRelativeVelocity.vyMetersPerSecond
            + robotRelativeVelocity.omegaRadiansPerSecond * robotToTurret.getX(),
        robotRelativeVelocity.omegaRadiansPerSecond);

    ChassisSpeeds fieldRelativeTurretVelocity = ChassisSpeeds.fromRobotRelativeSpeeds(
        turretRelativeVelocity, robotAngle);

    double lookaheadDistance = turretToTargetDistance;
    Translation2d lookaheadTurretPosition = turretPosition;

    for (int i = 0; i < MECHADV_LOOKAHEAD_ITERATIONS; i++) {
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

  public static ShootWhileMoveOutputs shootAtPose(Pose2d targetPose) {
    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();

    Pose2d estimatedPose = (RobotBase.isSimulation() || RobotState.getLocalization().getQuestNavIO() == null)
        ? RobotState.getDrive().getPose()
        : RobotState.getLocalization().getQuestNavIO().getRobotPose();
    ChassisSpeeds robotRelativeVelocity = RobotState.getDrive().getChassisSpeeds();

    estimatedPose = estimatedPose.exp(
        new Twist2d(
            robotRelativeVelocity.vxMetersPerSecond * MECHADV_PHASE_DELAY_SECONDS,
            robotRelativeVelocity.vyMetersPerSecond * MECHADV_PHASE_DELAY_SECONDS,
            robotRelativeVelocity.omegaRadiansPerSecond * MECHADV_PHASE_DELAY_SECONDS));

    Translation2d target = targetPose.getTranslation();

    Translation2d robotToTurret = PhysicalConstants.ROBOT_TO_TURRET;

    Translation2d turretPosition = estimatedPose.getTranslation()
        .plus(robotToTurret.rotateBy(estimatedPose.getRotation()));

    double turretToTargetDistance = target.getDistance(turretPosition);

    Rotation2d robotAngle = RobotState.getDrive().getRotation();

    ChassisSpeeds turretRelativeVelocity = new ChassisSpeeds(robotRelativeVelocity.vxMetersPerSecond - robotRelativeVelocity.omegaRadiansPerSecond * robotToTurret.getY(), robotRelativeVelocity.vyMetersPerSecond + robotRelativeVelocity.omegaRadiansPerSecond * robotToTurret.getX(), robotRelativeVelocity.omegaRadiansPerSecond);

    ChassisSpeeds fieldRelativeTurretVelocity = ChassisSpeeds.fromRobotRelativeSpeeds(
        turretRelativeVelocity, robotAngle);

    double lookaheadDistance = turretToTargetDistance;
    Translation2d lookaheadTurretPosition = turretPosition;

    for (int i = 0; i < MECHADV_LOOKAHEAD_ITERATIONS; i++) {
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

    Rotation2d crossTrackOffsetAngle = new Rotation2d(Math.asin(
        Math.max(-1.0, Math.min(1.0, robotToTurret.getY() / lookaheadDistance))));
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

  public static ShootWhileMoveOutputs calculateNemesis(Pose2d robotPose, ChassisSpeeds robotSpeeds) {
    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();

    Rotation2d robotHeading = robotPose.getRotation();
    double fieldVx = robotSpeeds.vxMetersPerSecond * robotHeading.getCos()
        - robotSpeeds.vyMetersPerSecond * robotHeading.getSin();
    double fieldVy = robotSpeeds.vxMetersPerSecond * robotHeading.getSin()
        + robotSpeeds.vyMetersPerSecond * robotHeading.getCos();

    double omega = robotSpeeds.omegaRadiansPerSecond;
    double tangentialRobotVy = omega * TURRET_OFFSET_FROM_CENTER_M;
    fieldVx += -tangentialRobotVy * robotHeading.getSin();
    fieldVy += tangentialRobotVy * robotHeading.getCos();

    boolean isRed;
    if (DriverStation.getAlliance().isPresent()) {
      isRed = DriverStation.getAlliance().get() == Alliance.Red;
    } else {
      isRed = false;
    }
    double targetX = isRed ? Red.HUB_CENTER_X : Blue.HUB_CENTER_X;
    double targetY = isRed ? Red.HUB_CENTER_Y : Blue.HUB_CENTER_Y;

    Translation2d turretPosition = robotPose.getTranslation().plus(PhysicalConstants.ROBOT_TO_TURRET.rotateBy(robotHeading));
    double predX = turretPosition.getX() + fieldVx * LATENCY_S;
    double predY = turretPosition.getY() + fieldVy * LATENCY_S;

    double dx = targetX - predX;
    double dy = targetY - predY;
    double horizDist = Math.hypot(dx, dy);

    double depthBiasFactor = Math.max(0.2, 1.0 - (horizDist - 2.0) / 6.0);
    double effectiveBias = 0.15 * depthBiasFactor;
    double lookupDist = horizDist + effectiveBias;

    double headingToTarget = Math.atan2(dy, dx);

    ShotLookupTable table = ShotLookupTable.getInstance();

    double idealAngle = getIdealAngleForDistance(lookupDist);
    for (int iter = 0; iter < 4; iter++) {
      double[] approxLookup = table.lookup(lookupDist, idealAngle);
      if (approxLookup == null)
        break;
      double approxTof = approxLookup[1];

      double adjDx = targetX - (predX + fieldVx * approxTof);
      double adjDy = targetY - (predY + fieldVy * approxTof);
      double newHorizDist = Math.hypot(adjDx, adjDy);
      double newDepthBiasFactor = Math.max(0.2, 1.0 - (newHorizDist - 2.0) / 6.0);
      double newEffectiveBias = 0.15 * newDepthBiasFactor;
      lookupDist = newHorizDist + newEffectiveBias;
      headingToTarget = Math.atan2(adjDy, adjDx);
      horizDist = newHorizDist;
      idealAngle = getIdealAngleForDistance(lookupDist);
    }

    double cosHeadingFinal = Math.cos(headingToTarget);
    double sinHeadingFinal = Math.sin(headingToTarget);

    double bestScore = Double.MAX_VALUE;
    boolean found = false;
    double bestEarthElevRad = 0.0;
    double bestEarthSpeed = 0.0;

    for (double elev = 49.0; elev <= 75.0; elev += 0.5) {
      double[] lookup = table.lookup(lookupDist, elev);
      if (lookup == null)
        continue;

      double earthSpeed = lookup[0];
      double tof = lookup[1];

      double elevRad = Math.toRadians(elev);
      double sinElev = Math.sin(elevRad);
      double cosElev = Math.cos(elevRad);
      double earthVz = earthSpeed * sinElev;
      double earthVh = earthSpeed * cosElev;

      double earthVx = earthVh * cosHeadingFinal;
      double earthVy = earthVh * sinHeadingFinal;

      double shooterVx = earthVx - fieldVx;
      double shooterVy = earthVy - fieldVy;

      double shooterVh = Math.hypot(shooterVx, shooterVy);
      double shooterSpeed = Math.hypot(shooterVh, earthVz);
      double shooterElevDeg = Math.toDegrees(Math.atan2(earthVz, shooterVh));

      double requiredMotorRPM = shooterSpeed / V_FACTOR;

      if (requiredMotorRPM > MOTOR_MAX_RPM)
        continue;
      if (shooterElevDeg < 49.0 || shooterElevDeg > 75.0)
        continue;

      double angleFromVert = 90.0 - shooterElevDeg;

      double angleScore = Math.abs(angleFromVert - idealAngle) / 45.0;
      double tofScore = Math.max(0.0, Math.min((tof - 0.3) / 1.2, 1.0));

      double speedPenalty = 0.0;
      if (shooterSpeed > 15.0) {
        speedPenalty = (shooterSpeed - 15.0) / 10.0;
      } else if (shooterSpeed < 6.0) {
        speedPenalty = (6.0 - shooterSpeed) / 6.0;
      }

      double score = 0.40 * angleScore + 0.30 * tofScore + 0.30 * speedPenalty;

      if (score < bestScore) {
        bestScore = score;

        outputs.flywheelRPM = requiredMotorRPM;

        double turretRad = Math.atan2(shooterVy, shooterVx);
        outputs.turretPositionDegrees = ((Math.toDegrees(turretRad) % 360) + 360) % 360;
        outputs.hoodPositionDegrees = angleFromVert;
        outputs.shotTime = tof;
        outputs.distToHub = horizDist;

        bestEarthElevRad = elevRad;
        bestEarthSpeed = earthSpeed;
        found = true;
      }
    }

    outputs.isPossible = found;
    return outputs;
  }

  private static double getIdealAngleForDistance(double distance) {
    if (distance <= IDEAL_ANGLE_CURVE[0][0])
      return IDEAL_ANGLE_CURVE[0][1];
    if (distance >= IDEAL_ANGLE_CURVE[IDEAL_ANGLE_CURVE.length - 1][0])
      return IDEAL_ANGLE_CURVE[IDEAL_ANGLE_CURVE.length - 1][1];

    for (int i = 0; i < IDEAL_ANGLE_CURVE.length - 1; i++) {
      double d1 = IDEAL_ANGLE_CURVE[i][0], a1 = IDEAL_ANGLE_CURVE[i][1];
      double d2 = IDEAL_ANGLE_CURVE[i + 1][0], a2 = IDEAL_ANGLE_CURVE[i + 1][1];
      if (distance >= d1 && distance <= d2) {
        double t = (distance - d1) / (d2 - d1);
        return a1 + t * (a2 - a1);
      }
    }
    return IDEAL_ANGLE_CURVE[IDEAL_ANGLE_CURVE.length - 1][1];
  }

  private static double getLauncherHeight(double hoodAngleDeg) {
    return (18.5 + 4.7 * Math.sin(Math.toRadians(hoodAngleDeg))) * 0.0254;
  }

  private static double getLiftCoefficient(double speed, double spinRate) {
    if (speed < 0.1)
      return 0.0;
    double spinFactor = Math.abs(spinRate) * BALL_RADIUS_M / speed;
    return Math.min(LIFT_COEF * spinFactor * 5.0, 0.5);
  }

  private static double calculateSpinForVelocity(double requiredMotorRPM) {
    double vBack = requiredMotorRPM * MOTOR_TO_FLYWHEEL_RATIO * RPM_TO_RADS * BACKSPIN_WHEEL_RADIUS_M;
    double vTop = requiredMotorRPM * MOTOR_TO_FLYWHEEL_RATIO * FLYWHEEL_TO_FLYWHEEL_RATIO * RPM_TO_RADS * TOPSPIN_WHEEL_RADIUS_M;
    return (vBack - vTop) / (2.0 * BALL_RADIUS_M);
  }

  private static double[] computeAcceleration(double vx, double vy, double vz, double spinRate) {
    double speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
    if (speed < 0.01)
      return new double[] { 0.0, 0.0, -G };

    double dragFactor = 0.5 * AIR_DENSITY * DRAG_COEF * BALL_CROSS_SECTION * speed / BALL_MASS_KG;
    double axDrag = -dragFactor * vx;
    double ayDrag = -dragFactor * vy;
    double azDrag = -dragFactor * vz;

    double cl = getLiftCoefficient(speed, spinRate);
    double liftFactor = 0.5 * AIR_DENSITY * cl * BALL_CROSS_SECTION * speed * speed / BALL_MASS_KG;

    double vhCurrent = Math.sqrt(vx * vx + vy * vy);
    double axLift = 0.0, ayLift = 0.0, azLift = 0.0;

    if (vhCurrent > 0.01) {
      axLift = liftFactor * (-vz / speed) * (vx / vhCurrent);
      ayLift = liftFactor * (-vz / speed) * (vy / vhCurrent);
      azLift = liftFactor * (vhCurrent / speed);
    }

    return new double[] { axDrag + axLift, ayDrag + ayLift, azDrag + azLift - G };
  }

  private static class SimulationResult {
    public double finalZ;
    public double time;
    public double horizDist;
    public boolean lipCleared;

    public SimulationResult(double finalZ, double time, double horizDist, boolean lipCleared) {
      this.finalZ = finalZ;
      this.time = time;
      this.horizDist = horizDist;
      this.lipCleared = lipCleared;
    }
  }

  private static SimulationResult simulateTrajectory(
      double v0, double elevAngle, double azimuth, double startZ, double spinRate, double targetHorizDist) {

    double dt = 0.02;
    double maxTime = 5.0;

    double vh = v0 * Math.cos(elevAngle);
    double vz = v0 * Math.sin(elevAngle);
    double vx = vh * Math.cos(azimuth);
    double vy = vh * Math.sin(azimuth);

    double x = 0.0, y = 0.0, z = startZ, t = 0.0;
    boolean lipCleared = true;
    double lipDist = targetHorizDist - HUB_RADIUS;
    if (lipDist >= 0) {
      lipCleared = false;
    }

    while (t < maxTime) {
      double currentHorizDist = Math.hypot(x, y);

      if (!lipCleared && lipDist >= 0) {
        if (currentHorizDist >= lipDist) {
          if (z >= HUB_HEIGHT_M) {
            lipCleared = true;
          } else {
            return new SimulationResult(z, t, currentHorizDist, false);
          }
        }
      }

      if (currentHorizDist >= targetHorizDist || z < 0) {
        return new SimulationResult(z, t, currentHorizDist, lipCleared);
      }

      double[] a1 = computeAcceleration(vx, vy, vz, spinRate);

      double vx2 = vx + 0.5 * dt * a1[0];
      double vy2 = vy + 0.5 * dt * a1[1];
      double vz2 = vz + 0.5 * dt * a1[2];
      double[] a2 = computeAcceleration(vx2, vy2, vz2, spinRate);

      double vx3 = vx + 0.5 * dt * a2[0];
      double vy3 = vy + 0.5 * dt * a2[1];
      double vz3 = vz + 0.5 * dt * a2[2];
      double[] a3 = computeAcceleration(vx3, vy3, vz3, spinRate);

      double vx4 = vx + dt * a3[0];
      double vy4 = vy + dt * a3[1];
      double vz4 = vz + dt * a3[2];
      double[] a4 = computeAcceleration(vx4, vy4, vz4, spinRate);

      vx += (dt / 6.0) * (a1[0] + 2 * a2[0] + 2 * a3[0] + a4[0]);
      vy += (dt / 6.0) * (a1[1] + 2 * a2[1] + 2 * a3[1] + a4[1]);
      vz += (dt / 6.0) * (a1[2] + 2 * a2[2] + 2 * a3[2] + a4[2]);

      x += vx * dt;
      y += vy * dt;
      z += vz * dt;
      t += dt;
    }

    return new SimulationResult(z, t, Math.hypot(x, y), lipCleared);
  }

  private static double findLaunchSpeedWithAero(
      double initialGuessSpeed, double horizDist, double vertDist, double elevAngle, double startZ,
      double robotVx, double robotVy, double headingToTarget) {

    double targetZ = startZ + vertDist;
    double vLow = initialGuessSpeed - 2.0;
    double vHigh = initialGuessSpeed + 2.0;

    for (int i = 0; i < 6; i++) {
      double vMid = (vLow + vHigh) / 2.0;

      // Calculate real spin from real velocity vector math
      double earthVz = vMid * Math.sin(elevAngle);
      double earthVh = vMid * Math.cos(elevAngle);
      double earthVx = earthVh * Math.cos(headingToTarget);
      double earthVy = earthVh * Math.sin(headingToTarget);

      double shooterVx = earthVx - robotVx;
      double shooterVy = earthVy - robotVy;
      double shooterSpeed = Math.sqrt(shooterVx * shooterVx + shooterVy * shooterVy + earthVz * earthVz);

      double requiredMotorRPM = shooterSpeed / V_FACTOR;
      double spinRate = calculateSpinForVelocity(requiredMotorRPM);

      SimulationResult sim = simulateTrajectory(vMid, elevAngle, 0.0, startZ, spinRate, horizDist);

      if (!sim.lipCleared) {
        vLow = vMid;
        continue;
      }

      double error = sim.finalZ - targetZ;
      if (Math.abs(error) < 0.05) {
        return vMid;
      }

      if (error < 0)
        vLow = vMid;
      else
        vHigh = vMid;
    }

    double finalV = (vLow + vHigh) / 2.0;
    double finalEarthVz = finalV * Math.sin(elevAngle);
    double finalEarthVh = finalV * Math.cos(elevAngle);
    double finalEarthVx = finalEarthVh * Math.cos(headingToTarget);
    double finalEarthVy = finalEarthVh * Math.sin(headingToTarget);
    double finalShooterVx = finalEarthVx - robotVx;
    double finalShooterVy = finalEarthVy - robotVy;
    double finalShooterSpeed = Math
        .sqrt(finalShooterVx * finalShooterVx + finalShooterVy * finalShooterVy + finalEarthVz * finalEarthVz);

    SimulationResult finalSim = simulateTrajectory(finalV, elevAngle, 0.0, startZ,
        calculateSpinForVelocity(finalShooterSpeed / V_FACTOR), horizDist);
    if (!finalSim.lipCleared || Math.abs(finalSim.finalZ - targetZ) > 0.5)
      return -1.0;

    return finalV;
  }
}
