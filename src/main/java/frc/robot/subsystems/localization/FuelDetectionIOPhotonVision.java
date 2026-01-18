package frc.robot.subsystems.localization;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.robot.RobotState;
import frc.robot.util.LoggedTunableNumber;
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
        inputs.fuelRotations[i] = threads[i].getFuelRotation();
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
    private Rotation2d fuelRotation = new Rotation2d();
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

    public Rotation2d getFuelRotation() {
      return fuelRotation;
    }

    public double getFuelYaw() {
      return -fuelYaw;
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
                  double realPitch = Math.atan2(mPitch, camFocalLength.getAsDouble());
                  double realYaw = Math.atan2(mYaw, camFocalLength.getAsDouble());
                  double x_z_mag = robotToCamera.getZ() / Math.sin(-realPitch + robotToCamera.getRotation().getY());
                  double x_comp = x_z_mag * Math.cos(realPitch);
                  double y_comp = x_z_mag * Math.tan(realYaw);
                  double z_comp = x_comp * Math.sin(realPitch);
                  Transform3d cameraToCoral =
                      new Transform3d(x_comp, -y_comp, z_comp, new Rotation3d(0, 0, 0));
                  double currentCoralYaw =
                      Math.toDegrees(Math.atan((y_comp - robotToCamera.getY()) / (x_comp - robotToCamera.getX())));
                  fuelPose =
                      new Pose3d(
                              robotPose.getX(),
                              robotPose.getY(),
                              0,
                              new Rotation3d(robotPose.getRotation()))
                          .plus(
                              robotToCamera.plus(cameraToCoral))
                          .toPose2d();

                  if (target != null) {
                    fuelYaw = currentCoralYaw;
                    fuelRotation = new Rotation2d(-currentCoralYaw);
                  }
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