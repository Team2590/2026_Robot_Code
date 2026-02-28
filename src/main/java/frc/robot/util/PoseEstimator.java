// Copyright (c) 2023 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.util;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.subsystems.localization.LocalizationConstants;
import frc.robot.subsystems.localization.PhotonRunnable;

/**
 * Creates and runs PhotonVision-based pose runnables on real hardware. Pose fusion is done by
 * the drive's SwerveDrivePoseEstimator; this class only provides the camera runnables and
 * the notifier that runs them.
 */
public class PoseEstimator {
  private final PhotonRunnable[] photonEstimators;
  private final Notifier photonNotifier;

  public PoseEstimator() {
    if (RobotBase.isReal()) {
      photonEstimators = createPhotonEstimators();
      photonNotifier = new Notifier(this::runPhotonEstimators);
      photonNotifier.setName("PhotonRunnable");
      photonNotifier.startPeriodic(0.02);
    } else {
      photonEstimators = new PhotonRunnable[0];
      photonNotifier = null;
    }
  }

  /** Legacy constructor for compatibility; stateStdDevs is ignored (fusion is in Drive). */
  public PoseEstimator(edu.wpi.first.math.Matrix<?, ?> stateStdDevs) {
    this();
  }

  private PhotonRunnable[] createPhotonEstimators() {
    String[] cameraNames = LocalizationConstants.PHOTON_CAMERA_NAMES;
    Transform3d[] cameraTransforms = LocalizationConstants.ROBOT_TO_PHOTON_CAMERA_TRANSFORMS;
    int cameraCount = Math.min(cameraNames.length, cameraTransforms.length);
    PhotonRunnable[] estimators = new PhotonRunnable[cameraCount];
    for (int i = 0; i < cameraCount; i++) {
      estimators[i] = new PhotonRunnable(cameraNames[i], cameraTransforms[i]);
    }
    return estimators;
  }

  private void runPhotonEstimators() {
    if (photonEstimators == null) {
      return;
    }
    for (var estimator : photonEstimators) {
      if (estimator != null) {
        estimator.run();
      }
    }
  }

  public PhotonRunnable[] getPhotonRunnables() {
    return photonEstimators;
  }
}
