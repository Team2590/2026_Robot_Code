package frc.robot.subsystems.objectdetection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.robot.RobotState;
import frc.robot.util.LoggedTunableNumber;
import java.util.ArrayList;
import java.util.List;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonTrackedTarget;

public class FuelDetectionIOPhotonVision implements FuelDetectionIO {
  private final FuelDetectionThread[] threads;
  private final Object observationLock = new Object();
  private static final int MAX_TARGETS_PER_THREAD = 8;

  public FuelDetectionIOPhotonVision(String[] names, Transform3d[] robotToCameraTransforms) {
    threads = new FuelDetectionThread[names.length];
    for (int i = 0; i < names.length; i++) {
      threads[i] = new FuelDetectionThread(names[i], robotToCameraTransforms[i]);
      threads[i].start();
    }
  }

  @Override
  public void updateInputs(FuelDetectionIOInputs inputs) {
    List<Pose2d> allPoses = new ArrayList<>();
    List<Double> allConfidences = new ArrayList<>();

    synchronized (observationLock) {
      for (int i = 0; i < threads.length; i++) {
        allPoses.addAll(threads[i].getDetectedPoses());
        allConfidences.addAll(threads[i].getConfidences());
      }
    }

    inputs.fuelPoses = allPoses.toArray(new Pose2d[0]);
    inputs.fuelConfidences = allConfidences.stream().mapToDouble(d -> d).toArray();
    inputs.totalFuelCount = allPoses.size();
  }

  class FuelDetectionThread extends Thread {
    private NetworkTableInstance instance = NetworkTableInstance.getDefault();
    private PhotonCamera FuelCam;
    private LoggedTunableNumber camFocalLength = new LoggedTunableNumber("Vision/FuelCamFocalLength", 1);

    private List<Pose2d> detectedPoses = new ArrayList<>();
    private List<Double> confidences = new ArrayList<>();

    private volatile boolean connected = false;
    private Transform3d robotToCamera;

    public FuelDetectionThread(String name, Transform3d robotToCamera) {
      this.FuelCam = new PhotonCamera(instance, name);
      this.robotToCamera = robotToCamera;
      setDaemon(true);
    }

    public List<Pose2d> getDetectedPoses() {
      return new ArrayList<>(detectedPoses);
    }

    public List<Double> getConfidences() {
      return new ArrayList<>(confidences);
    }

    @Override
    public void run() {
      while (!Thread.interrupted()) {
        try {
          connected = FuelCam.isConnected();
          var results = FuelCam.getAllUnreadResults();
          if (!results.isEmpty()) {
            var result = results.get(results.size() - 1);

            List<Pose2d> tempPoses = new ArrayList<>();
            List<Double> tempConfidences = new ArrayList<>();

            if (result.hasTargets()) {
              Pose2d robotPose = RobotState.getDrive().getPose();
              List<PhotonTrackedTarget> targets = result.getTargets();
              int count = Math.min(targets.size(), MAX_TARGETS_PER_THREAD);

              for (int i = 0; i < count; i++) {
                PhotonTrackedTarget target = targets.get(i);
                try {
                  // Math implementation reused
                  double mPitch = Math.toRadians(target.getPitch());
                  double mYaw = Math.toRadians(target.getYaw());
                  double realPitch = Math.atan2(mPitch, camFocalLength.getAsDouble());
                  double realYaw = Math.atan2(mYaw, camFocalLength.getAsDouble());
                  double x_z_mag = robotToCamera.getZ() / Math.sin(-realPitch + robotToCamera.getRotation().getY());

                  double x_comp = x_z_mag * Math.cos(realPitch);
                  double y_comp = x_z_mag * Math.tan(realYaw);
                  double z_comp = x_comp * Math.sin(realPitch);

                  Transform3d cameraToCoral = new Transform3d(x_comp, -y_comp, z_comp, new Rotation3d(0, 0, 0));
                  Pose2d fuelPose = new Pose3d(robotPose.getX(), robotPose.getY(), 0,
                      new Rotation3d(robotPose.getRotation()))
                      .plus(robotToCamera.plus(cameraToCoral)).toPose2d();

                  tempPoses.add(fuelPose);
                  tempConfidences.add(target.getArea());
                } catch (Exception e) {
                }
              }
            }

            synchronized (observationLock) {
              detectedPoses = tempPoses;
              confidences = tempConfidences;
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