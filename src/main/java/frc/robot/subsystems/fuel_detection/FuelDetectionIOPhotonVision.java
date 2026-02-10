package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.robot.RobotState;
import frc.robot.util.LoggedTunableNumber;

import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonTrackedTarget;

public class FuelDetectionIOPhotonVision implements FuelDetectionIO {
  private final FuelDetectionThread[] threads;
  private final Object observationLock = new Object();
  private LoggedTunableNumber camFocalLength =
    new LoggedTunableNumber("FuelDetection/FuelCamFocalLength", 1);

  public FuelDetectionIOPhotonVision(String[] names, Transform3d[] robotToCameraTransforms) {
    threads = new FuelDetectionThread[names.length];

    for(int i=0; i<names.length; i++){
      threads[i]=new FuelDetectionThread(names[i], robotToCameraTransforms[i]);
      threads[i].start();
    }
  }

  @Override
  public void updateInputs(FuelDetectionIOInputs inputs) {
    synchronized (observationLock) {
      for(int i=0; i<threads.length; i++){
        inputs.numTargets = new int[1];
        inputs.numTargets[0] = threads[i].getNumTargets();
        inputs.bestFuelPose = threads[i].getBestFuelPose();
      }
    }
  }

  class FuelDetectionThread extends Thread {
    private NetworkTableInstance instance = NetworkTableInstance.getDefault();
    private PhotonCamera FuelCam;
    public PhotonTrackedTarget target;

    private volatile boolean connected = false;
    private Transform3d robotToCamera;
    private int numTargets;
    private Pose3d bestFuelPose = new Pose3d();

    public FuelDetectionThread(String name, Transform3d robotToCamera) {
      this.FuelCam =
          new PhotonCamera(instance, name);
      this.robotToCamera = robotToCamera;
      setDaemon(true);
    }

    public boolean isConnected() {
      return connected;
    }

    public int getNumTargets() {
      return numTargets;
    }

    public Pose3d getBestFuelPose() {
      return bestFuelPose;
    }

    @Override
    public void run() {
      while (!Thread.interrupted()) {
        try {
          Pose2d robotPose = RobotState.getDrive().getPose();
          connected = FuelCam.isConnected();
          for (var result : FuelCam.getAllUnreadResults()) {
            synchronized (observationLock) {
              try {
                if (result.hasTargets()) {
                  target = result.getBestTarget();
                  numTargets = result.getTargets().size();
                  double mPitch = Math.toRadians(target.getPitch()); // Pitch from camera to target
                  double mYaw = Math.toRadians(target.getYaw());   // Yaw from camera to target
                  // Assume mRoll = 0, as not provided by target.getRoll() in the original context
                  double mRoll = 0.0;

                  // Apply the reversal for pitch and yaw as per user clarification
                  mPitch = -mPitch;
                  mYaw = -mYaw;

                  // Get current field-to-robot pose
                  Pose2d robotPose2d = RobotState.getDrive().getPose();
                  Pose3d fieldToRobotPose3d = new Pose3d(robotPose2d.getX(), robotPose2d.getY(), 0, new Rotation3d(0,0,robotPose2d.getRotation().getRadians()));

                  // Calculate field-to-camera pose
                  Pose3d fieldToCameraPose3d = fieldToRobotPose3d.plus(robotToCamera);

                  // Define the known absolute height of the fuel target in field coordinates
                  // This value needs to be configured correctly based on the actual target.
                  // Based on the previous code, 5.9 inches might be the total height of the fuel,
                  // and we're targeting its center. So, half its height from the ground.
                  final double kFuelTargetAbsoluteHeight = Units.inchesToMeters(5.9 / 2.0);

                  // Create a Rotation3d representing the target's orientation relative to the camera
                  // This rotates a vector from the camera's forward axis to the target.
                  // Assuming roll is 0 as target.getRoll() is not used.
                  Rotation3d targetOrientationInCameraFrame = new Rotation3d(mRoll, mPitch, mYaw);

                  // Create a unit vector pointing from the camera to the target in the camera's frame
                  // Start with a vector along the camera's +X axis (forward) and rotate it.
                  Translation3d unitVectorCameraToTarget = new Translation3d(1, 0, 0).rotateBy(targetOrientationInCameraFrame);

                  // Calculate the distance `d` along this unit vector to reach the target's absolute height
                  // fieldToCameraPose3d.getTranslation().getZ() is the camera's absolute Z height
                  // (fieldToCameraPose3d.getTranslation().getZ() + d * unitVectorCameraToTarget.getZ()) = kFuelTargetAbsoluteHeight
                  // d * unitVectorCameraToTarget.getZ() = kFuelTargetAbsoluteHeight - fieldToCameraPose3d.getTranslation().getZ()
                  // d = (kFuelTargetAbsoluteHeight - fieldToCameraPose3d.getTranslation().getZ()) / unitVectorCameraToTarget.getZ()
                  double d = (kFuelTargetAbsoluteHeight - fieldToCameraPose3d.getTranslation().getZ()) / unitVectorCameraToTarget.getZ();

                  // If d is negative, it means the target is behind the camera or above it in an impossible way
                  // Or unitVectorCameraToTarget.getZ() is zero (looking perfectly horizontal at different height)
                  if (Double.isNaN(d) || Double.isInfinite(d) || d < 0) {
                      // Cannot determine 3D position reliably, perhaps log an error or return null for this cycle
                      target = null;
                      break; // Skip to next iteration of the `for` loop (next result)
                  }

                  // Construct the Transform3d from camera to fuel. The rotation part is identity if we only care about position.
                  Transform3d cameraToFuel = new Transform3d(unitVectorCameraToTarget.times(d), new Rotation3d());

                  // Now, transform from camera frame to robot frame, then to field frame
                  Transform3d robotToFuel = robotToCamera.plus(cameraToFuel);
                  bestFuelPose = fieldToRobotPose3d.plus(robotToFuel);
                  Logger.recordOutput("FuelDetection/"+FuelCam.getName()+"/Fuel Pose", bestFuelPose.toPose2d());
                } else {
                  target = null;
                }
              } catch (NullPointerException e) {
                e.printStackTrace();
              }
            }
          }
          sleep(20);
        } catch (Exception e) {
          e.printStackTrace();
        }
      }
    }
  }
}