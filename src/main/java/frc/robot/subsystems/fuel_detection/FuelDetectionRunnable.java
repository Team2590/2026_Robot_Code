package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Notifier;
import frc.robot.RobotState;
import java.util.Arrays;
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

  private static final Pose3d EMPTY_POSE = new Pose3d();
  private static final int INITIAL_POSE_CAPACITY = 64;

  private volatile Pose3d bestFuelPose = new Pose3d();
  private volatile Pose3d[] seenFuelPoses = new Pose3d[0];
  private volatile int numTargets = 0;

  private Notifier notifier;
  private boolean notifierStarted = false;

  private final double[] bestFuelPoseRaw = new double[3];
  private boolean bestFuelPoseValid = false;
  private double[] seenFuelPosesBuffer = new double[INITIAL_POSE_CAPACITY * 3];
  private int seenFuelPoseCount = 0;

  // Custom long set to reduce per-loop allocations when de-duplicating poses
  private long[] poseKeyTable = new long[128];
  private int poseKeySize = 0;
  private boolean poseKeyHasZero = false;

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
    if (!notifierStarted) {
      notifier.startPeriodic(periodSeconds);
      notifierStarted = true;
    }
  }

  @Override
  public void run() {
    Pose2d robotPose2d = RobotState.getDrive().getPose();
    double robotX = robotPose2d.getX();
    double robotY = robotPose2d.getY();
    double robotYaw = robotPose2d.getRotation().getRadians();

    clearPoseKeys();
    seenFuelPoseCount = 0;
    bestFuelPoseValid = false;

    for (int i = 0; i < cameras.length; i++) {
      PhotonPipelineResult result = cameras[i].getLatestResult();
      Transform3d robotToCamera = robotToCameraTransforms[i];
      Translation3d robotToCameraTranslation = robotToCamera.getTranslation();
      Rotation3d robotToCameraRotation = robotToCamera.getRotation();

      double cosYaw = Math.cos(robotYaw);
      double sinYaw = Math.sin(robotYaw);
      double camTx =
          cosYaw * robotToCameraTranslation.getX()
              - sinYaw * robotToCameraTranslation.getY();
      double camTy =
          sinYaw * robotToCameraTranslation.getX()
              + cosYaw * robotToCameraTranslation.getY();
      double camTz = robotToCameraTranslation.getZ();

      double cameraX = robotX + camTx;
      double cameraY = robotY + camTy;
      double cameraZ = camTz;

      double camRoll = robotToCameraRotation.getX();
      double camPitch = robotToCameraRotation.getY();
      double camYaw = robotToCameraRotation.getZ();

      double cr = Math.cos(camRoll);
      double sr = Math.sin(camRoll);
      double cp = Math.cos(camPitch);
      double sp = Math.sin(camPitch);
      double cy = Math.cos(camYaw);
      double sy = Math.sin(camYaw);

      // Rotation matrix for camera in robot frame: Rz(yaw) * Ry(pitch) * Rx(roll)
      double r00 = cy * cp;
      double r01 = cy * sp * sr - sy * cr;
      double r02 = cy * sp * cr + sy * sr;
      double r10 = sy * cp;
      double r11 = sy * sp * sr + cy * cr;
      double r12 = sy * sp * cr - cy * sr;
      double r20 = -sp;
      double r21 = cp * sr;
      double r22 = cp * cr;

      // Compose with robot yaw in field frame (rotate about Z)
      double f00 = cosYaw * r00 - sinYaw * r10;
      double f01 = cosYaw * r01 - sinYaw * r11;
      double f02 = cosYaw * r02 - sinYaw * r12;
      double f10 = sinYaw * r00 + cosYaw * r10;
      double f11 = sinYaw * r01 + cosYaw * r11;
      double f12 = sinYaw * r02 + cosYaw * r12;
      double f20 = r20;
      double f21 = r21;
      double f22 = r22;
      int cameraTargets = 0;

      if (result.hasTargets()) {
        for (PhotonTrackedTarget target : result.getTargets()) {
          double yawRad = Units.degreesToRadians(-target.getYaw());
          double pitchRad = Units.degreesToRadians(target.getPitch());

          double cameraHeight = cameraZ;
          double deltaZ = cameraHeight - FUEL_TARGET_HEIGHT_METERS;
          double groundDist = deltaZ / Math.tan(pitchRad);

          double xCam = groundDist * Math.cos(yawRad);
          double yCam = groundDist * Math.sin(yawRad);
          double zCam = -deltaZ;

          double dx = f00 * xCam + f01 * yCam + f02 * zCam;
          double dy = f10 * xCam + f11 * yCam + f12 * zCam;
          double dz = f20 * xCam + f21 * yCam + f22 * zCam;

          double fieldX = cameraX + dx;
          double fieldY = cameraY + dy;
          double fieldZ = cameraZ + dz;

          if (addUniquePose(fieldX, fieldY, fieldZ)) {
            appendPose(fieldX, fieldY, fieldZ);
          }
          cameraTargets++;
          if (!bestFuelPoseValid) {
            bestFuelPoseRaw[0] = fieldX;
            bestFuelPoseRaw[1] = fieldY;
            bestFuelPoseRaw[2] = fieldZ;
            bestFuelPoseValid = true;
          }
        }
      }

      Logger.recordOutput(
          "FuelDetection/" + cameraNames[i] + "/NumTargets", cameraTargets);
    }

    bestFuelPose = bestFuelPoseValid
        ? new Pose3d(bestFuelPoseRaw[0], bestFuelPoseRaw[1], bestFuelPoseRaw[2], new Rotation3d())
        : EMPTY_POSE;
    numTargets = seenFuelPoseCount;
    logOutputs();
  }

  private void logOutputs() {
    Logger.recordOutput("FuelDetection/TotalUniqueFuels", numTargets);
    Logger.recordOutput(
        "FuelDetection/SeenFuelPosesRaw",
        Arrays.copyOf(seenFuelPosesBuffer, seenFuelPoseCount * 3));
    if (bestFuelPoseValid) {
      Logger.recordOutput("FuelDetection/BestFuelPoseRaw", bestFuelPoseRaw);
    }
  }

  public Pose3d getBestFuelPose() {
    return bestFuelPose;
  }

  public Pose3d[] getSeenFuelPoses() {
    Pose3d[] poses = new Pose3d[seenFuelPoseCount];
    for (int i = 0; i < seenFuelPoseCount; i++) {
      int base = i * 3;
      poses[i] =
          new Pose3d(
              seenFuelPosesBuffer[base],
              seenFuelPosesBuffer[base + 1],
              seenFuelPosesBuffer[base + 2],
              new Rotation3d());
    }
    return poses;
  }

  public int getNumTargets() {
    return numTargets;
  }

  private void appendPose(double x, double y, double z) {
    int index = seenFuelPoseCount * 3;
    if (index + 3 > seenFuelPosesBuffer.length) {
      int newLength = Math.max(seenFuelPosesBuffer.length * 2, index + 3);
      seenFuelPosesBuffer = Arrays.copyOf(seenFuelPosesBuffer, newLength);
    }
    seenFuelPosesBuffer[index] = x;
    seenFuelPosesBuffer[index + 1] = y;
    seenFuelPosesBuffer[index + 2] = z;
    seenFuelPoseCount++;
  }

  private void clearPoseKeys() {
    if (poseKeySize > 0) {
      Arrays.fill(poseKeyTable, 0L);
      poseKeySize = 0;
      poseKeyHasZero = false;
    }
  }

  private boolean addUniquePose(double x, double y, double z) {
    long key = mixPoseKey(x, y, z);
    if (key == 0L) {
      if (poseKeyHasZero) {
        return false;
      }
      poseKeyHasZero = true;
      poseKeySize++;
      return true;
    }

    if (poseKeySize * 2 >= poseKeyTable.length) {
      rehashPoseKeys();
    }

    int mask = poseKeyTable.length - 1;
    int slot = (int) (key ^ (key >>> 32)) & mask;
    while (true) {
      long current = poseKeyTable[slot];
      if (current == 0L) {
        poseKeyTable[slot] = key;
        poseKeySize++;
        return true;
      }
      if (current == key) {
        return false;
      }
      slot = (slot + 1) & mask;
    }
  }

  private void rehashPoseKeys() {
    long[] oldTable = poseKeyTable;
    long[] newTable = new long[oldTable.length * 2];
    poseKeyTable = newTable;
    poseKeySize = poseKeyHasZero ? 1 : 0;
    for (long key : oldTable) {
      if (key == 0L) {
        continue;
      }
      int mask = newTable.length - 1;
      int slot = (int) (key ^ (key >>> 32)) & mask;
      while (newTable[slot] != 0L) {
        slot = (slot + 1) & mask;
      }
      newTable[slot] = key;
      poseKeySize++;
    }
  }

  private static long mixPoseKey(double x, double y, double z) {
    long h1 = Double.doubleToLongBits(x);
    long h2 = Double.doubleToLongBits(y);
    long h3 = Double.doubleToLongBits(z);
    long h = h1 * 0x9E3779B97F4A7C15L;
    h ^= Long.rotateLeft(h2, 21);
    h ^= Long.rotateLeft(h3, 42);
    h ^= (h >>> 33);
    h *= 0xC2B2AE3D27D4EB4FL;
    h ^= (h >>> 29);
    h *= 0x165667B19E3779F9L;
    h ^= (h >>> 32);
    return h;
  }
}
