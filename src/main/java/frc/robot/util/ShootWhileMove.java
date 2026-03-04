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
    double vTop = requiredMotorRPM * MOTOR_TO_FLYWHEEL_RATIO * RPM_TO_RADS * TOPSPIN_WHEEL_RADIUS_M;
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
          if (z >= (HUB_HEIGHT_M + 0.05)) { // 5cm margin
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
      double tof = lookup[1]; // ToF from pre-computed table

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
        outputs.turretPositionDegrees = Math.toDegrees(turretRad);
        outputs.hoodPositionDegrees = angleFromVert;
        outputs.shotTime = tof;
        outputs.distToHub = horizDist;

        bestEarthElevRad = elevRad;
        bestEarthSpeed = earthSpeed;
        found = true;
      }
    }

    if (found) {
      double startZ = getLauncherHeight(outputs.hoodPositionDegrees);
      double vertDist = HUB_HEIGHT_M - startZ;
      double exactSpeed = findLaunchSpeedWithAero(
          bestEarthSpeed, lookupDist, vertDist, bestEarthElevRad, startZ, fieldVx, fieldVy, headingToTarget);

      if (exactSpeed > 0) {
        double finalEarthVz = exactSpeed * Math.sin(bestEarthElevRad);
        double finalEarthVh = exactSpeed * Math.cos(bestEarthElevRad);
        double finalEarthVx = finalEarthVh * Math.cos(headingToTarget);
        double finalEarthVy = finalEarthVh * Math.sin(headingToTarget);
        double finalShooterVx = finalEarthVx - fieldVx;
        double finalShooterVy = finalEarthVy - fieldVy;
        double finalShooterSpeed = Math
            .sqrt(finalShooterVx * finalShooterVx + finalShooterVy * finalShooterVy + finalEarthVz * finalEarthVz);
        outputs.flywheelRPM = finalShooterSpeed / V_FACTOR;
      }
    }

    outputs.isPossible = found;
    return outputs;
  }

  public static ShootWhileMoveOutputs shootAtPose(Pose2d robotPose, ChassisSpeeds robotSpeeds, Pose2d targetPose) {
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

    double targetX = targetPose.getX();
    double targetY = targetPose.getY();
    double predX = robotPose.getX() + fieldVx * LATENCY_S;
    double predY = robotPose.getY() + fieldVy * LATENCY_S;

    double horizDist = Math.hypot(targetX - predX, targetY - predY);
    double headingToTarget = Math.atan2(targetY - predY, targetX - predX);

    double hoodAngle = getIdealAngleForDistance(horizDist);
    double elevRad = Math.toRadians(90.0 - hoodAngle);
    double startZ = getLauncherHeight(hoodAngle);
    double sinElev = Math.sin(elevRad);
    double cosElev = Math.cos(elevRad);

    double sin2Elev = Math.sin(2.0 * elevRad);
    double speedGuess = (Math.abs(sin2Elev) > 0.01) ? Math.sqrt(horizDist * G / sin2Elev) : horizDist * 2.0;

    double estimatedTof = (cosElev > 0.01) ? horizDist / (speedGuess * cosElev) : 1.0;
    for (int iter = 0; iter < 2; iter++) {
      double adjDx = targetX - (predX + fieldVx * estimatedTof);
      double adjDy = targetY - (predY + fieldVy * estimatedTof);
      horizDist = Math.hypot(adjDx, adjDy);
      headingToTarget = Math.atan2(adjDy, adjDx);

      hoodAngle = getIdealAngleForDistance(horizDist);
      elevRad = Math.toRadians(90.0 - hoodAngle);
      sinElev = Math.sin(elevRad);
      cosElev = Math.cos(elevRad);
      sin2Elev = Math.sin(2.0 * elevRad);
      speedGuess = (Math.abs(sin2Elev) > 0.01) ? Math.sqrt(horizDist * G / sin2Elev) : horizDist * 2.0;
      startZ = getLauncherHeight(hoodAngle);
      estimatedTof = (cosElev > 0.01) ? horizDist / (speedGuess * cosElev) : 1.0;
    }

    double vLow = Math.max(1.0, speedGuess * 0.6);
    double vHigh = speedGuess * 1.6;
    double earthSpeed = -1.0;

    for (int i = 0; i < 8; i++) {
      double vMid = (vLow + vHigh) / 2.0;

      double eVz = vMid * Math.sin(elevRad);
      double eVh = vMid * Math.cos(elevRad);
      double sVx = eVh * Math.cos(headingToTarget) - fieldVx;
      double sVy = eVh * Math.sin(headingToTarget) - fieldVy;
      double spinRate = calculateSpinForVelocity(Math.sqrt(sVx * sVx + sVy * sVy + eVz * eVz) / V_FACTOR);

      double dt = 0.02;
      double svx = vMid * Math.cos(elevRad), svy = 0.0, svz = vMid * Math.sin(elevRad);
      double sx = 0.0, sy = 0.0, sz = startZ, st = 0.0;
      while (st < 5.0) {
        if (sz <= 0 && st > 0.1)
          break;
        double[] a1 = computeAcceleration(svx, svy, svz, spinRate);
        double[] a2 = computeAcceleration(svx + 0.5 * dt * a1[0], svy + 0.5 * dt * a1[1], svz + 0.5 * dt * a1[2],
            spinRate);
        double[] a3 = computeAcceleration(svx + 0.5 * dt * a2[0], svy + 0.5 * dt * a2[1], svz + 0.5 * dt * a2[2],
            spinRate);
        double[] a4 = computeAcceleration(svx + dt * a3[0], svy + dt * a3[1], svz + dt * a3[2], spinRate);
        svx += (dt / 6.0) * (a1[0] + 2 * a2[0] + 2 * a3[0] + a4[0]);
        svy += (dt / 6.0) * (a1[1] + 2 * a2[1] + 2 * a3[1] + a4[1]);
        svz += (dt / 6.0) * (a1[2] + 2 * a2[2] + 2 * a3[2] + a4[2]);
        sx += svx * dt;
        sy += svy * dt;
        sz += svz * dt;
        st += dt;
      }
      double landingDist = Math.hypot(sx, sy);

      if (landingDist < horizDist)
        vLow = vMid;
      else
        vHigh = vMid;
      if (Math.abs(landingDist - horizDist) < 0.15) {
        earthSpeed = vMid;
        break;
      }
    }

    if (earthSpeed < 0)
      earthSpeed = (vLow + vHigh) / 2.0;

    double earthVz = earthSpeed * sinElev;
    double earthVh = earthSpeed * cosElev;
    double shooterVx = earthVh * Math.cos(headingToTarget) - fieldVx;
    double shooterVy = earthVh * Math.sin(headingToTarget) - fieldVy;
    double shooterSpeed = Math.sqrt(shooterVx * shooterVx + shooterVy * shooterVy + earthVz * earthVz);

    double requiredMotorRPM = shooterSpeed / V_FACTOR;
    if (requiredMotorRPM > MOTOR_MAX_RPM) {
      outputs.isPossible = false;
      return outputs;
    }

    outputs.flywheelRPM = requiredMotorRPM;
    outputs.turretPositionDegrees = Math.toDegrees(Math.atan2(shooterVy, shooterVx));
    outputs.hoodPositionDegrees = hoodAngle;
    outputs.shotTime = estimatedTof;
    outputs.distToHub = horizDist;
    outputs.isPossible = true;
    return outputs;
  }

  public static ShootWhileMoveOutputs shootAtPose(Pose2d targetPose) {
    return shootAtPose(RobotState.getDrive().getPose(), RobotState.getDrive().getChassisSpeeds(), targetPose);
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
