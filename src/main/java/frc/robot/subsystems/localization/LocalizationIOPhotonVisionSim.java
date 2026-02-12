package frc.robot.subsystems.localization;

import static frc.robot.subsystems.localization.LocalizationConstants.aprilTagLayout;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.math.geometry.Pose2d;
import java.util.List;
import java.util.function.Supplier;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

/** IO implementation for physics sim using PhotonVision simulator. */
public class LocalizationIOPhotonVisionSim extends LocalizationIOPhotonVision {
  private static VisionSystemSim visionSim;
  private final Supplier<Pose2d> poseSupplier;

  /**
   * Creates a new VisionIOPhotonVisionSim with multiple cameras.
   *
   * @param cameraConfigs List of camera configurations
   * @param poseSupplier Supplier for the robot pose to use in simulation
   */
  public LocalizationIOPhotonVisionSim(List<CameraConfig> cameraConfigs, Supplier<Pose2d> poseSupplier) {
    super(cameraConfigs);
    this.poseSupplier = poseSupplier;

    // Initialize vision sim
    if (visionSim == null) {
      visionSim = new VisionSystemSim("main");
      visionSim.addAprilTags(aprilTagLayout);
    }

    // Add sim cameras for each camera config
    var cameraProperties = new SimCameraProperties();
    for (CameraThread thread : cameraThreads) {
      PhotonCameraSim cameraSim = new PhotonCameraSim(thread.getCamera(), cameraProperties);
      visionSim.addCamera(cameraSim, thread.getRobotToCamera());
    }
  }

  @Override
  public void updateInputs(LocalizationIOInputs inputs) {
    visionSim.update(poseSupplier.get());
    super.updateInputs(inputs);
  }
}