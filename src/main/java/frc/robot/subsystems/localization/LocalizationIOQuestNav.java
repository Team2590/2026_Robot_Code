package frc.robot.subsystems.localization;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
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
import org.littletonrobotics.junction.Logger;

public class LocalizationIOQuestNav implements LocalizationIO {
  private static final PoseObservation[] EMPTY_POSE_OBSERVATIONS = new PoseObservation[0];
  private static final int[] EMPTY_TAG_IDS = new int[0];
  private static final TargetObservation DUMMY_TARGET_OBSERVATION =
      new TargetObservation(new Rotation2d(), new Rotation2d());

  private final QuestNav questNav;
  private final String name;

  private final Transform2d robotToQuest2d =
      new Transform2d(
          LocalizationConstants.robotToQuest.getX(),
          LocalizationConstants.robotToQuest.getY(),
          new Rotation2d(LocalizationConstants.robotToQuest.getRotation().getZ()));
  private final Transform2d questToRobot2d = robotToQuest2d.inverse();

  private final RollingAveragePose2d rollingAvg = new RollingAveragePose2d(10);
  private final PoseObservation[] singleObservationArray = new PoseObservation[1];

  /** Lock protecting cached state written by QuestNavThread and read by updateInputs/getters. */
  private final Object observationLock = new Object();

  /** Cached state from the background thread (only read/write under observationLock). */
  private boolean cachedConnected;

  private Pose2d cachedQuestPose = new Pose2d();
  private Pose2d cachedRobotPose = new Pose2d();
  private double cachedQuestTimestamp;

  /** When non-null, the background thread will call questNav.setPose and then clear this. */
  private volatile Pose3d pendingPoseReset;

  private final Thread questNavThread;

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
    this.questNavThread = new QuestNavThread();
    this.questNavThread.setDaemon(true);
    this.questNavThread.start();
  }

  public LocalizationIOQuestNav(String name, QuestNav questNav) {
    this.name = name;
    this.questNav = questNav;
    this.questNavThread = new QuestNavThread();
    this.questNavThread.setDaemon(true);
    this.questNavThread.start();
  }

  /**
   * Background thread that runs QuestNav I/O (commandPeriodic, getAllUnreadPoseFrames, NT
   * cleanup) so the main robot thread is never blocked by Quest communication.
   */
  private class QuestNavThread extends Thread {
    QuestNavThread() {
      super("QuestNav-IO");
    }

    @Override
    public void run() {
      while (!Thread.interrupted()) {
        try {
          // Apply pending pose reset from main thread (e.g. at start of auto)
          Pose3d pending = pendingPoseReset;
          if (pending != null) {
            questNav.setPose(pending);
            pendingPoseReset = null;
          }

          questNav.commandPeriodic();
          boolean connected = questNav.isConnected();

          Pose2d questPose = cachedQuestPose;
          Pose2d robotPose = cachedRobotPose;
          double questTs = 0.0;

          if (connected) {
            PoseFrame[] poseFrames = questNav.getAllUnreadPoseFrames();
            if (poseFrames.length > 0) {
              questPose = poseFrames[poseFrames.length - 1].questPose3d().toPose2d();
              robotPose = questPose.plus(questToRobot2d);
              questTs = questTimestamp.get();
            }
            cleanUpQuestNavMessages();
          }

          synchronized (observationLock) {
            cachedConnected = connected;
            cachedQuestPose = questPose;
            cachedRobotPose = robotPose;
            cachedQuestTimestamp = questTs;
          }
        } catch (Exception e) {
          // Avoid killing the thread on transient errors
        }
      }
    }
  }

  @Override
  public void updateInputs(LocalizationIOInputs inputs) {
    synchronized (observationLock) {
      inputs.connected = cachedConnected;

      if (cachedConnected) {
        Logger.recordOutput("Localization/questPose", cachedQuestPose);
        Logger.recordOutput("Localization/robotPoseViaQuest", cachedRobotPose);

        double timestamp = Timer.getFPGATimestamp() - cachedQuestTimestamp;

        Pose3d robotPose3d =
            new Pose3d(
                cachedRobotPose.getX(),
                cachedRobotPose.getY(),
                0,
                new Rotation3d(
                    0, 0, cachedRobotPose.getRotation().getRadians()));

        singleObservationArray[0] =
            new PoseObservation(
                timestamp,
                robotPose3d,
                0.0,
                1,
                0.0,
                LocalizationIO.PoseObservationType.QUESTNAV);
        inputs.poseObservations = singleObservationArray;
        inputs.latestTargetObservation = DUMMY_TARGET_OBSERVATION;
        inputs.tagIds = EMPTY_TAG_IDS;
      } else {
        inputs.poseObservations = EMPTY_POSE_OBSERVATIONS;
      }
    }
  }

  public void updateAverageRobotPose() {
    rollingAvg.addPose(getRobotPose());
  }

  public Pose2d getAverageRobotPose() {
    return rollingAvg.getAveragePose();
  }

  /**
   * Gets the pose of the robot on the field (from cached QuestNav data).
   *
   * @return pose of the robot
   */
  public Pose2d getRobotPose() {
    synchronized (observationLock) {
      return cachedRobotPose;
    }
  }

  /**
   * Gets the pose of the Quest on the field (from cached QuestNav data).
   *
   * @return pose of the Quest
   */
  public Pose2d getQuestPose() {
    synchronized (observationLock) {
      return cachedQuestPose;
    }
  }

  /**
   * Returns if the Quest is connected
   *
   * @return true if the Quest is connected
   */
  public boolean isConnected() {
    return ((RobotController.getFPGATime() - questBatteryPercent.getLastChange()) / 1000.0) < 30.0;
  }

  /**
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
   * is usually called at the start of the autonomous period. The reset is applied by the QuestNav
   * background thread so the main thread does not block.
   *
   * @param newPose new robot pose
   */
  public void resetPose() {
    pendingPoseReset = new Pose3d().plus(LocalizationConstants.robotToQuest);
  }

  public void resetPose(Pose3d pose) {
    pendingPoseReset = pose;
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