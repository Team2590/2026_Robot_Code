package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import frc.robot.RobotState;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class FuelDetectionIOPhotonVision implements FuelDetectionIO {
  private final FuelDetectionThread[] threads;
  private final Object observationLock = new Object();

  public FuelDetectionIOPhotonVision(String[] names, Transform3d[] robotToCameraTransforms) {
    threads = new FuelDetectionThread[names.length];

    for (int i = 0; i < names.length; i++) {
      threads[i] = new FuelDetectionThread(names[i], robotToCameraTransforms[i]);
      threads[i].start();
    }
  }

  @Override
  public void updateInputs(FuelDetectionIOInputs inputs) {
    Set<Pose3d> uniquePoses = new HashSet<>();
    Pose3d bestPose = new Pose3d();
    int totalTargets = 0;

    synchronized (observationLock) {
      for (FuelDetectionThread thread : threads) {
        totalTargets += thread.getNumTargets();
        uniquePoses.addAll(thread.getSeenPoses());
        // Simple "best" logic: take the first valid one
        if (bestPose.equals(new Pose3d())) {
          bestPose = thread.getBestFuelPose();
        }
      }
    }
    
    inputs.bestFuelPose = bestPose;
    inputs.seenFuelPoses = uniquePoses.toArray(new Pose3d[0]);
    inputs.numTargets = new int[] {uniquePoses.size()};
  }

  class FuelDetectionThread extends Thread {
    private final PhotonCamera fuelCam;
    private final Transform3d robotToCamera;

    // Thread-safe volatile members for latest data
    private volatile int numTargets = 0;
    private volatile Pose3d bestFuelPose = new Pose3d();
    private volatile List<Pose3d> seenPoses = Collections.emptyList();

    public FuelDetectionThread(String name, Transform3d robotToCamera) {
      this.fuelCam = new PhotonCamera(name);
      this.robotToCamera = robotToCamera;
      setDaemon(true);
    }

    public int getNumTargets() {
      return numTargets;
    }

    public Pose3d getBestFuelPose() {
      return bestFuelPose;
    }

    public List<Pose3d> getSeenPoses() {
      return seenPoses;
    }

    @Override
    public void run() {
      while (!Thread.interrupted()) {
        try {
          // Get robot's 2D pose
          Pose2d robotPose2d = RobotState.getDrive().getPose();
          // Convert to 3D pose, assuming robot is flat on the ground
          Pose3d robotPose = new Pose3d(
              robotPose2d.getX(),
              robotPose2d.getY(),
              0.0,
              new Rotation3d(0.0, 0.0, robotPose2d.getRotation().getRadians()));
          PhotonPipelineResult result = fuelCam.getLatestResult();

          // Process results and prepare new data
          List<Pose3d> newSeenPoses = new ArrayList<>();
          Pose3d newBestFuelPose = new Pose3d();

          if (result.hasTargets()) {
            for (PhotonTrackedTarget target : result.getTargets()) {
              // --- Manual Trigonometric Pose Calculation ---

              // Get yaw and pitch from target, converting to WPILib's coordinate system (CCW+ for yaw)
              double yawRad = Units.degreesToRadians(-target.getYaw());
              // Use pitch as positive-down for tan() calculation
              double pitchRad = Units.degreesToRadians(target.getPitch());

              // Calculate camera's absolute height on the field
              double cameraHeight = robotPose.plus(robotToCamera).getZ();

              // Calculate vertical distance from camera to target
              // Assumes a fixed, known height for the fuel on the field
              final double FUEL_TARGET_HEIGHT_METERS = Units.inchesToMeters(2.45);
              double deltaZ = cameraHeight - FUEL_TARGET_HEIGHT_METERS;

              // Calculate horizontal distance to the target
              double groundDist = deltaZ / Math.tan(pitchRad);

              // Decompose horizontal distance into x and y in the camera's frame
              // +x is forward, +y is left
              double x = groundDist * Math.cos(yawRad);
              double y = groundDist * Math.sin(yawRad);

              // Create the transform from the camera to the target
              // The z component is negative because the target is below the camera
              Transform3d cameraToTarget = new Transform3d(new Translation3d(x, y, -deltaZ), new Rotation3d());
              
              // Calculate the final field-relative pose of the target
              Pose3d fieldToTarget = robotPose.plus(robotToCamera).plus(cameraToTarget);
              newSeenPoses.add(fieldToTarget);
            }
            
            // The first target in the list is the "best" one per PhotonVision
            if (!newSeenPoses.isEmpty()) {
              newBestFuelPose = newSeenPoses.get(0);
            }
          }

          // Safely update the volatile members
          synchronized (observationLock) {
            this.numTargets = newSeenPoses.size();
            this.seenPoses = newSeenPoses;
            this.bestFuelPose = newBestFuelPose;
          }

          // Wait for the next cycle
          sleep(20);
        } catch (Exception e) {
          // A disconnected camera can cause exceptions, so we'll just ignore them
        }
      }
    }
  }
}