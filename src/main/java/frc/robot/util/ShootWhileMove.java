package frc.robot.util;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;

import java.io.File;
import java.io.IOException;

import frc.robot.RobotState;
import frc.robot.GamepieceSimConstants;

public class ShootWhileMove {

  private static final double HUB_CENTER_X = 4.501;
  private static final double HUB_CENTER_Y = 4.045;

  private static final double MAX_RPM = 6000.0;
  private static final double MOTOR_TO_BACKSPIN_RATIO = 8.0 / 6.0;
  private static final double MOTOR_TO_TOPSPIN_RATIO = 7.0 / 6.0;

  public static class ShootWhileMoveOutputs {
    public double motorRPM = 0.0;
    public double backspinRPM = 0.0;
    public double topspinRPM = 0.0;
    public Rotation2d turretAngle = new Rotation2d(); // Field relative
    public Rotation2d hoodAngle = new Rotation2d(); // From vertical which is what to set hood to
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
   * Call this update loop to get the latest turret/hood/flywheel setpoints.
   * 
   * @return ShootWhileMoveOutputs object containing targets
   */
  public static ShootWhileMoveOutputs updateOutputs() {
    return calculate(RobotState.getDrive().getPose(), RobotState.getDrive().getChassisSpeeds());
  }

  public static ShootWhileMoveOutputs calculate(Pose2d robotPose, ChassisSpeeds robotSpeeds) {
    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();

    // Get robot state
    Rotation2d robotHeading = robotPose.getRotation();
    double omega = robotSpeeds.omegaRadiansPerSecond;

    double shotOffsetX = GamepieceSimConstants.LAUNCHER_X_OFFSET;
    double shotOffsetY = GamepieceSimConstants.LAUNCHER_Y_OFFSET;
    double tanVelX_robot = shotOffsetY * omega;
    double tanVelY_robot = -shotOffsetX * omega;
    double tanVx = tanVelX_robot * robotHeading.getCos() - tanVelY_robot * robotHeading.getSin();
    double tanVy = tanVelX_robot * robotHeading.getSin() + tanVelY_robot * robotHeading.getCos();

    double robotVx = robotSpeeds.vxMetersPerSecond * robotHeading.getCos()
        - robotSpeeds.vyMetersPerSecond * robotHeading.getSin();
    double robotVy = robotSpeeds.vxMetersPerSecond * robotHeading.getSin()
        + robotSpeeds.vyMetersPerSecond * robotHeading.getCos();
    double fieldVx = robotVx + tanVx;
    double fieldVy = robotVy + tanVy;

    double targetX = HUB_CENTER_X;
    double targetY = HUB_CENTER_Y;

    double launchX = robotPose.getX() + shotOffsetX * robotHeading.getCos() - shotOffsetY * robotHeading.getSin();
    double launchY = robotPose.getY() + shotOffsetX * robotHeading.getSin() + shotOffsetY * robotHeading.getCos();

    double latency = RobotBase.isSimulation() ? 0.0 : 0.005;
    double predX = launchX + fieldVx * latency;
    double predY = launchY + fieldVy * latency;

    double dx = targetX - predX;
    double dy = targetY - predY;
    double horizDist = Math.hypot(dx, dy);

    double depthBiasFactor = Math.max(0.2, 1.0 - (horizDist - 2.0) / 6.0);
    double effectiveBias = 0.15 * depthBiasFactor;
    double lookupDist = horizDist + effectiveBias;

    double approxAngleFromVert = lookupDist * 4.4;
    double centerElevDeg = 90.0 - approxAngleFromVert;
    centerElevDeg = Math.max(45.0, Math.min(centerElevDeg, 74.0));

    ShotLookupTable table = ShotLookupTable.getInstance();

    double bestDiff = Double.MAX_VALUE;
    double bestElevDeg = 0.0;
    boolean found = false;

    double headingToTarget = Math.atan2(dy, dx);
    double cosHeading = Math.cos(headingToTarget);
    double sinHeading = Math.sin(headingToTarget);

    for (double elev = 45.0; elev <= 74.0; elev += 0.5) {
      double[] lookup = table.lookup(lookupDist, elev);
      if (lookup == null)
        continue;

      double earthSpeed = lookup[0];
      double tof = lookup[1];

      double elevRad = Math.toRadians(elev);
      double earthVz = earthSpeed * Math.sin(elevRad);
      double earthVh = earthSpeed * Math.cos(elevRad);

      double earthVx = earthVh * cosHeading;
      double earthVy = earthVh * sinHeading;

      double shooterVx = earthVx - fieldVx;
      double shooterVy = earthVy - fieldVy;

      double shooterVh = Math.hypot(shooterVx, shooterVy);
      double shooterSpeed = Math.hypot(shooterVh, earthVz);
      double shooterElevRad = Math.atan2(earthVz, shooterVh);
      double shooterElevDeg = Math.toDegrees(shooterElevRad);

      double rpmToRads = 2 * Math.PI / 60.0;
      double vPerRpmBack = MOTOR_TO_BACKSPIN_RATIO * (4.0 * 0.0254 / 2.0) * rpmToRads;
      double vPerRpmTop = MOTOR_TO_TOPSPIN_RATIO * (2.0 * 0.0254 / 2.0) * rpmToRads;

      double vFactor = (vPerRpmBack + vPerRpmTop) / 2.0;
      double requiredRPM = shooterSpeed / vFactor;

      if (requiredRPM > MAX_RPM)
        continue;
      if (shooterElevDeg < 45.0 || shooterElevDeg > 74.0)
        continue;

      double diff = Math.abs(shooterElevDeg - centerElevDeg);
      if (diff < bestDiff) {
        bestDiff = diff;
        bestElevDeg = shooterElevDeg;

        outputs.motorRPM = requiredRPM;
        outputs.backspinRPM = requiredRPM * MOTOR_TO_BACKSPIN_RATIO;
        outputs.topspinRPM = requiredRPM * MOTOR_TO_TOPSPIN_RATIO;

        double turretRad = Math.atan2(shooterVy, shooterVx);
        outputs.turretAngle = new Rotation2d(turretRad);
        outputs.hoodAngle = Rotation2d.fromDegrees(90.0 - bestElevDeg);
        outputs.shotTime = tof;
        outputs.distToHub = horizDist;

        found = true;
      }
    }

    outputs.isPossible = found;
    return outputs;
  }
}
