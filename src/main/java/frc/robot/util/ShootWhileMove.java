package frc.robot.util;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Filesystem;

import java.io.File;
import java.io.IOException;

import frc.robot.RobotState;

public class ShootWhileMove {

  // Field target
  private static final double HUB_CENTER_X = 3.497;
  private static final double HUB_CENTER_Y = 4.045;

  // Motor and gearing constants (1:1 flywheel-to-flywheel, 1.5:1
  // motor-to-flywheel)
  private static final double MOTOR_MAX_RPM = 6000.0;
  private static final double MOTOR_TO_FLYWHEEL_RATIO = 1.0 / 1.5;

  private static final double BACKSPIN_WHEEL_RADIUS_M = (4.0 * 0.0254) / 2.0;
  private static final double TOPSPIN_WHEEL_RADIUS_M = (2.0 * 0.0254) / 2.0;

  private static final double LATENCY_S = 0.05;

  // Turret offset from robot center of rotation
  private static final double TURRET_OFFSET_FROM_CENTER_M = 7.0 * 0.0254;

  // Precomputed velocity factor
  private static final double RPM_TO_RADS = 2.0 * Math.PI / 60.0;
  private static final double V_PER_RPM_BACK = MOTOR_TO_FLYWHEEL_RATIO * BACKSPIN_WHEEL_RADIUS_M * RPM_TO_RADS;
  private static final double V_PER_RPM_TOP = MOTOR_TO_FLYWHEEL_RATIO * TOPSPIN_WHEEL_RADIUS_M * RPM_TO_RADS;
  private static final double V_FACTOR = (V_PER_RPM_BACK + V_PER_RPM_TOP) / 2.0;

  // Ideal angle curve
  private static final double[][] IDEAL_ANGLE_CURVE = {
      { 1.0, 18.0 }, { 2.0, 22.0 }, { 3.0, 26.0 }, { 4.0, 30.0 },
      { 5.0, 33.0 }, { 6.0, 36.0 }, { 7.0, 39.0 }, { 8.0, 42.0 }
  };

  public static class ShootWhileMoveOutputs {
    public double flywheelRPM = 0.0;
    public double turretPositionDegrees = 0.0; // Field-relative turret heading
    public double hoodPositionDegrees = 0.0; // Hood angle from vertical
    public double shotTime = 0.0;
    public double distToHub = 0.0;

    public boolean isPossible = false;
  }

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

  /**
   * Main function to get optimal shot parameters.
   * Call this each update loop to get the latest turret/hood/flywheel setpoints.
   *
   * @return ShootWhileMoveOutputs with motorRPM, turretAngle, hoodAngle
   */
  public static ShootWhileMoveOutputs updateOutputs() {
    return calculate(RobotState.getDrive().getPose(), RobotState.getDrive().getChassisSpeeds());
  }

  public static ShootWhileMoveOutputs calculate(Pose2d robotPose, ChassisSpeeds robotSpeeds) {
    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();

    // Convert robot-relative chassis speeds to field-relative
    Rotation2d robotHeading = robotPose.getRotation();
    double fieldVx = robotSpeeds.vxMetersPerSecond * robotHeading.getCos()
        - robotSpeeds.vyMetersPerSecond * robotHeading.getSin();
    double fieldVy = robotSpeeds.vxMetersPerSecond * robotHeading.getSin()
        + robotSpeeds.vyMetersPerSecond * robotHeading.getCos();

    // Add tangential velocity from robot rotation at turret offset
    double omega = robotSpeeds.omegaRadiansPerSecond;
    double tangentialRobotVy = omega * TURRET_OFFSET_FROM_CENTER_M;
    fieldVx += -tangentialRobotVy * robotHeading.getSin();
    fieldVy += tangentialRobotVy * robotHeading.getCos();

    double targetX = HUB_CENTER_X;
    double targetY = HUB_CENTER_Y;

    double predX = robotPose.getX() + fieldVx * LATENCY_S;
    double predY = robotPose.getY() + fieldVy * LATENCY_S;

    double dx = targetX - predX;
    double dy = targetY - predY;
    double horizDist = Math.hypot(dx, dy);

    // Depth bias aim slightly past rim center
    double depthBiasFactor = Math.max(0.2, 1.0 - (horizDist - 2.0) / 6.0);
    double effectiveBias = 0.15 * depthBiasFactor;
    double lookupDist = horizDist + effectiveBias;

    double headingToTarget = Math.atan2(dy, dx);
    double cosHeading = Math.cos(headingToTarget);
    double sinHeading = Math.sin(headingToTarget);

    ShotLookupTable table = ShotLookupTable.getInstance();

    double bestScore = Double.MAX_VALUE;
    boolean found = false;
    double idealAngle = getIdealAngleForDistance(lookupDist);

    for (double elev = 45.0; elev <= 74.0; elev += 0.5) {
      double[] lookup = table.lookup(lookupDist, elev);
      if (lookup == null)
        continue;

      double earthSpeed = lookup[0];
      double tof = lookup[1]; // ToF from pre-computed table

      double elevRad = Math.toRadians(elev);
      double sinElev = Math.sin(elevRad);
      double cosElev = Math.cos(elevRad);
      double earthVz = earthSpeed * sinElev;
      double earthVh = earthSpeed * cosElev;

      double earthVx = earthVh * cosHeading;
      double earthVy = earthVh * sinHeading;

      double shooterVx = earthVx - fieldVx;
      double shooterVy = earthVy - fieldVy;

      double shooterVh = Math.hypot(shooterVx, shooterVy);
      double shooterSpeed = Math.hypot(shooterVh, earthVz);
      double shooterElevDeg = Math.toDegrees(Math.atan2(earthVz, shooterVh));

      double requiredMotorRPM = shooterSpeed / V_FACTOR;

      if (requiredMotorRPM > MOTOR_MAX_RPM)
        continue;
      if (shooterElevDeg < 45.0 || shooterElevDeg > 74.0)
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
        outputs.turretPositionDegrees = Math.toDegrees(turretRad);
        outputs.hoodPositionDegrees = angleFromVert;
        outputs.shotTime = tof;
        outputs.distToHub = horizDist;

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
}
