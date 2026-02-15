package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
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
          Pose3d robotPose = new Pose3d(
            RobotState.getDrive().getPose().getX(),
            RobotState.getDrive().getPose().getY(),
            0,
            new Rotation3d(RobotState.getDrive().getPose().getRotation())
          );
          PhotonPipelineResult result = fuelCam.getLatestResult();

          // Process results and prepare new data
          List<Pose3d> newSeenPoses = new ArrayList<>();
          Pose3d newBestFuelPose = new Pose3d();

          if (result.hasTargets()) {
            for (PhotonTrackedTarget target : result.getTargets()) {
              // Calculate the field-relative pose of the target
              Transform3d cameraToTarget = target.getBestCameraToTarget();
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