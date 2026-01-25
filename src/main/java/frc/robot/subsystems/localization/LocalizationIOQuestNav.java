package frc.robot.subsystems.localization;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.FloatArraySubscriber;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.util.RollingAveragePose2d;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;

public class LocalizationIOQuestNav implements LocalizationIO {
  private final QuestNav questNav;
  private final String name;

  private Pose2d questPose = new Pose2d();
  private Pose2d robotPose = new Pose2d();
  private Transform2d robotToQuest2d = new Transform2d(
    LocalizationConstants.robotToQuest.getX(),
    LocalizationConstants.robotToQuest.getY(),
    new Rotation2d(LocalizationConstants.robotToQuest.getRotation().getZ())
  );

  // private final Transform2d robotToQuest =
  //     new Transform2d(Units.inchesToMeters(0), Units.inchesToMeters(0), Rotation2d.fromDegrees(0));
  private final RollingAveragePose2d rollingAvg = new RollingAveragePose2d(10);

  // Configure Network Tables topics (questnav/...) to communicate with the Quest HMD
  NetworkTableInstance nt4Instance = NetworkTableInstance.getDefault();
  NetworkTable nt4Table = nt4Instance.getTable("questnav");
  private IntegerSubscriber questMiso = nt4Table.getIntegerTopic("miso").subscribe(0);
  private IntegerPublisher questMosi = nt4Table.getIntegerTopic("mosi").publish();

  // Subscribe to the Network Tables questnav data topics
  private DoubleSubscriber questTimestamp = nt4Table.getDoubleTopic("timestamp").subscribe(0.0f);
  private FloatArraySubscriber questPosition =
      nt4Table.getFloatArrayTopic("position").subscribe(new float[] {0.0f, 0.0f, 0.0f});
  private FloatArraySubscriber questQuaternion =
      nt4Table.getFloatArrayTopic("quaternion").subscribe(new float[] {0.0f, 0.0f, 0.0f, 0.0f});
  private FloatArraySubscriber questEulerAngles =
      nt4Table.getFloatArrayTopic("eulerAngles").subscribe(new float[] {0.0f, 0.0f, 0.0f});
  private DoubleSubscriber questBatteryPercent =
      nt4Table.getDoubleTopic("batteryPercent").subscribe(0.0f);

  public LocalizationIOQuestNav(String name) {
    this.name = name;
    this.questNav = new QuestNav();
  }

  public LocalizationIOQuestNav(String name, QuestNav questNav) {
    this.name = name;
    this.questNav = questNav;
    
  }

  @Override
  public void updateInputs(LocalizationIOInputs inputs) {
    questNav.commandPeriodic();
    inputs.connected = questNav.isConnected();

    // Only update if connected
    if (inputs.connected) {
      PoseFrame[] poseFrames = questNav.getAllUnreadPoseFrames();
      if (poseFrames.length > 0) {
        questPose = poseFrames[poseFrames.length - 1].questPose3d().toPose2d();
        robotPose = questPose.transformBy(robotToQuest2d.inverse());
      }

      Logger.recordOutput("Localization/questPose", getQuestPose());
      Logger.recordOutput("Localization/robotPoseViaQuest", getRobotPose());

      List<PoseObservation> observations = new ArrayList<>();
      double timestamp = Timer.getFPGATimestamp() - getTimestamp(); // Approximate latency

      // QuestNav only provides robot pose directly, not camera pose.
      // We will assume a dummy camera pose and then convert it to robot pose later
      // The current Vision.java converts from camera to robot pose,
      // so we will provide robot pose as camera pose here and adjust Vision.java to handle it.
      // Alternatively, we could convert QuestNav's robot pose to a dummy camera pose using
      // robotToCamera transform, but that might be more complex.

      // For now, let's just pass the robot pose directly as the observation pose
      // and update the Vision subsystem to handle it.

      // A simple solution is to return the robot's pose directly as the observation.pose,
      // and ensure the Vision subsystem uses this directly as a robot pose, not a camera pose.
      // This means we might need to modify Vision.java to have a specific path for QuestNav
      // observations that are already in robot frame.

      // Another way: create a dummy Transform3d that represents a "camera" at the robot's center,
      // facing forward, and then apply that transform to QuestNav's robot pose to get a "camera"
      // pose.
      // This keeps the Vision subsystem's logic more consistent.

      // Let's use the second approach to keep Vision.java generic.
      // Assuming a dummy camera at (0,0,0) with no rotation relative to the robot.
      // This means QuestNav's robot pose IS the "camera" pose from QuestNav's perspective.
      // Vision.java will then subtract robotToCamera transform.

      // So, the pose returned by getRobotPose() is effectively the origin of the "QuestNav camera".
      // We need to apply the robotToCamera transform in reverse to get the robot pose.
      // The Vision subsystem's consumer expects a robot pose, so QuestNav.getRobotPose() is
      // directly usable.

      // Let's simplify and directly provide QuestNav's robot pose as a Pose3d observation.
      // This implies that Vision.java should treat QuestNav observations as *robot poses*, not
      // *camera poses*.
      // We'll need a way to distinguish this.

      // Okay, looking at the Vision.java again, it uses `observation.type() ==
      // PoseObservationType.QUESTNAV`.
      // This means QuestNav observations are treated differently. So we can directly pass robot
      // pose.
      Pose3d robotPose3d =
          new Pose3d(
              getRobotPose().getX(),
              getRobotPose().getY(),
              0,
              new Rotation3d(
                  0, 0, getRobotPose().getRotation().getRadians())); // Assuming Z=0 for QuestNav

      observations.add(
          new PoseObservation(
              timestamp,
              robotPose3d,
              0.0, // Ambiguity is not provided by QuestNav directly, set to 0
              1, // Assume 1 tag, as it's a single pose source
              0.0, // Average tag distance not applicable
              LocalizationIO.PoseObservationType.QUESTNAV));
      inputs.poseObservations = observations.toArray(new PoseObservation[0]);
      inputs.latestTargetObservation =
          new TargetObservation(new Rotation2d(), new Rotation2d()); // Dummy
      inputs.tagIds = new int[0]; // No AprilTag IDs from QuestNav
    } else {
      inputs.poseObservations = new PoseObservation[0];
    }
    cleanUpQuestNavMessages();
  }

  public void updateAverageRobotPose() {
    rollingAvg.addPose(getRobotPose());
  }

  public Pose2d getAverageRobotPose() {
    return rollingAvg.getAveragePose();
  }

  /**
   * Gets the pose of the robot on the field
   *
   * @return pose of the robot
   */
  public Pose2d getRobotPose() {
    return robotPose;
  }

  /**
   * Gets the pose of the Quest on the field
   *
   * @return pose of the Quest
   */
  public Pose2d getQuestPose() {
    return questPose;
  }

  /**
   * Returns if the Quest is connected
   *
   * @return true if the Quest is connected
   */
  public boolean isConnected() {
    // System.out.println("FPGATime: " + RobotController.getFPGATime());
    // System.out.println("Last Change: " + questBatteryPercent.getLastChange());
    // System.out.println(
    //     "Diff: " + (RobotController.getFPGATime() - questBatteryPercent.getLastChange()) /
    // 1000.0);
    return ((RobotController.getFPGATime() - questBatteryPercent.getLastChange()) / 1000.0) < 30.0;
  }

  /*
   * Gets the battery percent of the Quest.
   *
   * @return battery percent of the Quest
   */
  public double getBatteryPercent() {
    return questBatteryPercent.get();
  }

  /**
   * Gets the raw Rotation3d of the Quest
   *
   * @return Rotation3d of the Quest, not adjusted for the reset pose
   */
  public Rotation3d getQuaternion() {
    float[] qqFloats = questQuaternion.get();
    return new Rotation3d(new Quaternion(qqFloats[0], qqFloats[1], qqFloats[2], qqFloats[3]));
  }

  /**
   * Gets the Quests's timestamp
   *
   * @return the Quest timestamp
   */
  public double getTimestamp() {
    return questTimestamp.get();
  }

  /**
   * Set the robot's pose on the field. This is useful to seed the robot to a known position. This
   * is usually called at the start of the autonomous period.
   *
   * @param newPose new robot pose
   */
  public void resetPose() {
    questNav.setPose(new Pose3d().plus(LocalizationConstants.robotToQuest));
  }

  public void resetPose(Pose3d pose){
    questNav.setPose(pose.plus(LocalizationConstants.robotToQuest));
  }

  /**
   * Clean up questnav subroutine messages after processing on the headset. Call this each iteration
   * to reset the command after it has been processed.
   */
  public void cleanUpQuestNavMessages() {
    if (questMiso.get() == 99) {
      questMosi.set(0);
    }
  }

  /**
   * Gets the raw pose of the oculus, relative to the position where it started
   *
   * @return pose of the oculus
   */
  private Pose2d getUncorrectedOculusPose() {
    var eulerAngles = questEulerAngles.get();
    var rotation = Rotation2d.fromDegrees(-Math.IEEEremainder(eulerAngles[1], 360d));

    var questnavPosition = questPosition.get();
    var translation = new Translation2d(questnavPosition[2], -questnavPosition[0]);
    return new Pose2d(translation, rotation);
  }
}