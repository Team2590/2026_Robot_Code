package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Notifier;
import frc.robot.RobotState;
import java.util.HashSet;
import java.util.Set;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/** Runnable that detects fuel pieces using PhotonVision (real or sim). */
public class FuelDetectionRunnable implements Runnable {
  private static final double FUEL_TARGET_HEIGHT_METERS = Units.inchesToMeters(2.45);

  private final PhotonCamera[] cameras;
  private final Transform3d[] robotToCameraTransforms;
  private final String[] cameraNames;

  private volatile Pose3d bestFuelPose = new Pose3d();
  private volatile Pose3d[] seenFuelPoses = new Pose3d[0];
  private volatile int numTargets = 0;

  private Notifier notifier;

  /** Real hardware constructor using default left/right camera constants. */
  public FuelDetectionRunnable() {
    this(
        FuelDetectionConstants.FUEL_CAMERA_NAMES,
        FuelDetectionConstants.ROBOT_TO_FUEL_CAMERA_TRANSFORMS);
  }

  /** Real hardware constructor. */
  public FuelDetectionRunnable(String[] names, Transform3d[] robotToCameraTransforms) {
    int count = Math.min(names.length, robotToCameraTransforms.length);
    this.cameras = new PhotonCamera[count];
    this.robotToCameraTransforms = new Transform3d[count];
    this.cameraNames = new String[count];
    for (int i = 0; i < count; i++) {
      this.cameras[i] = new PhotonCamera(names[i]);
      this.robotToCameraTransforms[i] = robotToCameraTransforms[i];
      this.cameraNames[i] = names[i];
    }
  }

  public void startPeriodic(double periodSeconds) {
    if (notifier == null) {
      notifier = new Notifier(this);
      notifier.setName("FuelDetectionRunnable");
    }
    notifier.startPeriodic(periodSeconds);
  }

  @Override
  public void run() {
    Pose2d robotPose2d = RobotState.getDrive().getPose();
    Pose3d robotPose =
        new Pose3d(
            robotPose2d.getX(),
            robotPose2d.getY(),
            0.0,
            new Rotation3d(0.0, 0.0, robotPose2d.getRotation().getRadians()));

    Set<Pose3d> uniquePoses = new HashSet<>();
    Pose3d bestPose = new Pose3d();

    for (int i = 0; i < cameras.length; i++) {
      PhotonPipelineResult result = cameras[i].getLatestResult();
      Transform3d robotToCamera = robotToCameraTransforms[i];
      int cameraTargets = 0;

      if (result.hasTargets()) {
        for (PhotonTrackedTarget target : result.getTargets()) {
          double yawRad = Units.degreesToRadians(-target.getYaw());
          double pitchRad = Units.degreesToRadians(target.getPitch());

          double cameraHeight = robotPose.plus(robotToCamera).getZ();
          double deltaZ = cameraHeight - FUEL_TARGET_HEIGHT_METERS;
          double groundDist = deltaZ / Math.tan(pitchRad);

          double x = groundDist * Math.cos(yawRad);
          double y = groundDist * Math.sin(yawRad);

          Transform3d cameraToTarget =
              new Transform3d(new Translation3d(x, y, -deltaZ), new Rotation3d());
          Pose3d fieldToTarget = robotPose.plus(robotToCamera).plus(cameraToTarget);
          uniquePoses.add(fieldToTarget);
          cameraTargets++;
          if (bestPose.equals(new Pose3d())) {
            bestPose = fieldToTarget;
          }
        }
      }

      Logger.recordOutput(
          "FuelDetection/" + cameraNames[i] + "/NumTargets", cameraTargets);
    }

    bestFuelPose = bestPose;
    seenFuelPoses = uniquePoses.toArray(new Pose3d[0]);
    numTargets = seenFuelPoses.length;
    logOutputs();
  }

  private void logOutputs() {
    Logger.recordOutput("FuelDetection/TotalUniqueFuels", numTargets);
    Logger.recordOutput("FuelDetection/SeenFuelPoses", seenFuelPoses);
    if (bestFuelPose != null && !bestFuelPose.equals(new Pose3d())) {
      Logger.recordOutput("FuelDetection/BestFuelPose", bestFuelPose);
    }
  }

  public Pose3d getBestFuelPose() {
    return bestFuelPose;
  }

  public Pose3d[] getSeenFuelPoses() {
    return seenFuelPoses;
  }

  public int getNumTargets() {
    return numTargets;
  }
}
