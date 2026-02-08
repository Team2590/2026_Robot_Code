package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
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
      Pose2d robotPose = RobotState.getDrive().getPose();
      while (!Thread.interrupted()) {
        try {
          connected = FuelCam.isConnected();
          for (var result : FuelCam.getAllUnreadResults()) {
            synchronized (observationLock) {
              try {
                if (result.hasTargets()) {
                  target = result.getBestTarget();
                  numTargets = result.getTargets().size();
                  double mPitch = Math.toRadians(target.getPitch());
                  double mYaw = Math.toRadians(target.getYaw());
                  double realX = robotToCamera.getZ() / Math.tan(mPitch + robotToCamera.getRotation().getY());
                  double realY = realX * Math.tan(mYaw + robotToCamera.getRotation().getZ());
                  double realZ = robotToCamera.getZ() - Units.inchesToMeters(5.9/2);
                  Transform3d cameraToFuel = new Transform3d(realX, realY, realZ, new Rotation3d());
                  Transform3d robotToFuel = robotToCamera.plus(cameraToFuel);
                  
                  bestFuelPose = new Pose3d(robotPose.getX(),robotPose.getY(),0,new Rotation3d(0,0,robotPose.getRotation().getRadians())).plus(robotToFuel);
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