package frc.robot.subsystems.localization;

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
  private FuelUpdates[] fuelUpdates;

  public FuelDetectionIOPhotonVision(String[] names, Transform3d[] robotToCameraTransforms) {
    threads = new FuelDetectionThread[names.length];
    fuelUpdates = new FuelUpdates[names.length];
    for(int i=0; i<names.length; i++){
      threads[i]=new FuelDetectionThread(names[i], robotToCameraTransforms[i]);
      threads[i].start();
    }
  }

  @Override
  public void updateInputs(FuelDetectionIOInputs inputs) {
    synchronized (observationLock) {
      for(int i=0; i<threads.length; i++){
        inputs.fuelPoses[i] = threads[i].getFuelPose();
        inputs.fuelYaws[i] = threads[i].getFuelYaw();
        inputs.numTargets[i] = threads[i].getNumTargets();
        fuelUpdates[i].setBestFuel(threads[i].getFuelPose());
        fuelUpdates[i].setNumFuel(threads[i].getNumTargets());
      }
    }
  }

  class FuelUpdates {
    private int numFuel;
    private Pose2d bestFuel;
    
    public FuelUpdates(int numFuel, Pose2d bestFuel){
      this.numFuel = numFuel;
      this.bestFuel = bestFuel; 
    }

    public int getNumFuel(){
      return numFuel;
    }

    public Pose2d getBestFuel(){
      return bestFuel;
    }

    public void setNumFuel(int numFuel){
      this.numFuel = numFuel;
    }

    public void setBestFuel(Pose2d bestFuel){
      this.bestFuel = bestFuel;
    }
  }

  public FuelUpdates[] getFuelUpdates(){
    return fuelUpdates;
  }

  class FuelDetectionThread extends Thread {
    private NetworkTableInstance instance = NetworkTableInstance.getDefault();
    private PhotonCamera FuelCam;
    public PhotonTrackedTarget target;
    private LoggedTunableNumber camFocalLength =
        new LoggedTunableNumber("Vision/FuelCamFocalLength", 1);
    private double fuelXOffset = 0;
    private double fuelYOffset = 0;
    private double fuelYaw = 0;
    private Pose2d fuelPose = RobotState.getDrive().getPose();
    private volatile boolean connected = false;
    private Transform3d robotToCamera;
    private int numTargets;

    public FuelDetectionThread(String name, Transform3d robotToCamera) {
      this.FuelCam =
          new PhotonCamera(instance, name);
      this.robotToCamera = robotToCamera;
      setDaemon(true);
    }

    public boolean isConnected() {
      return connected;
    }

    public Pose2d getFuelPose() {
      return fuelPose;
    }

    public double getFuelYaw() {
      return fuelYaw;
    }

    public int getNumTargets() {
      return numTargets;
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
                  
                  fuelPose = new Pose3d(robotPose.getX(),robotPose.getY(),0,new Rotation3d(0,0,robotPose.getRotation().getRadians())).plus(robotToFuel).toPose2d();
                  if (robotToFuel.getX() != 0) {
                    fuelYaw = Math.tan(robotToFuel.getY()/robotToFuel.getX());
                  }
                  Logger.recordOutput("Vision/"+FuelCam.getName()+"/Fuel Pose", fuelPose);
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