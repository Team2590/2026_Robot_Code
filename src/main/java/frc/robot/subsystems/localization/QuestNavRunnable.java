package frc.robot.subsystems.localization;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.FloatArraySubscriber;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.util.PoseEstimator.TimestampedVisionUpdate;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;
import java.util.ArrayList;
import java.util.ArrayDeque;
import org.littletonrobotics.junction.Logger;

/** Runnable that gets QuestNav data from the Quest HMD. */
public class QuestNavRunnable implements Runnable {
  private final QuestNav questNav;
  private final String name;

  public final ArrayList<TimestampedVisionUpdate> updates = new ArrayList<>();
  public Pose2d questPose = new Pose2d();
  private Pose2d robotPose = new Pose2d();
  private final Transform2d robotToQuest2d =
      new Transform2d(
          LocalizationConstants.robotToQuest.getX(),
          LocalizationConstants.robotToQuest.getY(),
          new Rotation2d(LocalizationConstants.robotToQuest.getRotation().getZ()));

  private final RollingAveragePose2dLocal rollingAvg = new RollingAveragePose2dLocal(10);

  // Configure Network Tables topics (questnav/...) to communicate with the Quest HMD
  private final NetworkTableInstance nt4Instance = NetworkTableInstance.getDefault();
  private final NetworkTable nt4Table = nt4Instance.getTable("questnav");
  private final IntegerSubscriber questMiso = nt4Table.getIntegerTopic("miso").subscribe(0);
  private final IntegerPublisher questMosi = nt4Table.getIntegerTopic("mosi").publish();

  // Subscribe to the Network Tables questnav data topics
  private final DoubleSubscriber questTimestamp = nt4Table.getDoubleTopic("timestamp").subscribe(0.0f);
  private final FloatArraySubscriber questPosition =
      nt4Table.getFloatArrayTopic("position").subscribe(new float[] {0.0f, 0.0f, 0.0f});
  private final FloatArraySubscriber questQuaternion =
      nt4Table.getFloatArrayTopic("quaternion").subscribe(new float[] {0.0f, 0.0f, 0.0f, 0.0f});
  private final FloatArraySubscriber questEulerAngles =
      nt4Table.getFloatArrayTopic("eulerAngles").subscribe(new float[] {0.0f, 0.0f, 0.0f});
  private final DoubleSubscriber questBatteryPercent =
      nt4Table.getDoubleTopic("batteryPercent").subscribe(0.0f);

  private Matrix<N3, N1> latestStdDevs = VecBuilder.fill(0.02, 0.02, 0.035);

  public QuestNavRunnable(String name) {
    this(name, new QuestNav());
  }

  public QuestNavRunnable(String name, QuestNav questNav) {
    this.name = name;
    this.questNav = questNav;
  }

  @Override
  public void run() {
    latestStdDevs = getCurrentStdDevs();
    questNav.commandPeriodic();
    if (!questNav.isConnected()) {
      updates.clear();
      cleanUpQuestNavMessages();
      return;
    }

    PoseFrame[] poseFrames = questNav.getAllUnreadPoseFrames();
    if (poseFrames.length > 0) {
      questPose = poseFrames[poseFrames.length - 1].questPose3d().toPose2d();
      robotPose = questPose.plus(robotToQuest2d.inverse());
    }

    Logger.recordOutput("Localization/" + name + "/questPose", getQuestPose());
    Logger.recordOutput("Localization/" + name + "/robotPoseViaQuest", robotPose);

    double timestamp = Timer.getFPGATimestamp() - getTimestamp(); // Approximate latency
    updates.clear();
    updates.add(new TimestampedVisionUpdate(timestamp, robotPose, latestStdDevs));

    cleanUpQuestNavMessages();
  }

  public void updateAverageRobotPose() {
    rollingAvg.addPose(getRobotPose());
  }

  public Pose2d getAverageRobotPose() {
    return rollingAvg.getAveragePose();
  }

  /** Gets the pose of the robot on the field. */
  public Pose2d getRobotPose() {
    return robotPose;
  }

  /** Gets the pose of the Quest on the field. */
  public Pose2d getQuestPose() {
    return questPose;
  }

  /** Returns true if the Quest is connected. */
  public boolean isConnected() {
    return ((RobotController.getFPGATime() - questBatteryPercent.getLastChange()) / 1000.0) < 30.0;
  }

  /** Gets the battery percent of the Quest. */
  public double getBatteryPercent() {
    return questBatteryPercent.get();
  }

  public Matrix<N3, N1> getLatestStdDevs() {
    return latestStdDevs;
  }

  /** Gets the raw Rotation3d of the Quest. */
  public Rotation3d getQuaternion() {
    float[] qqFloats = questQuaternion.get();
    return new Rotation3d(new Quaternion(qqFloats[0], qqFloats[1], qqFloats[2], qqFloats[3]));
  }

  /** Gets the Quest's timestamp. */
  public double getTimestamp() {
    return questTimestamp.get();
  }

  /** Set the robot's pose on the field to the default Quest offset. */
  public void resetPose() {
    questNav.setPose(new Pose3d().plus(LocalizationConstants.robotToQuest));
  }

  public void resetPose(Pose3d pose) {
    questNav.setPose(pose);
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

  /** Gets the raw pose of the oculus, relative to the position where it started. */
  private Pose2d getUncorrectedOculusPose() {
    var eulerAngles = questEulerAngles.get();
    var rotation = Rotation2d.fromDegrees(-Math.IEEEremainder(eulerAngles[1], 360d));

    var questnavPosition = questPosition.get();
    var translation = new Translation2d(questnavPosition[2], -questnavPosition[0]);
    return new Pose2d(translation, rotation);
  }

  private Matrix<N3, N1> getCurrentStdDevs() {
    boolean updateQuest = DriverStation.isDSAttached() && DriverStation.isDisabled();
    if (updateQuest) {
      return VecBuilder.fill(1000000, 1000000, 1000000);
    }
    return VecBuilder.fill(0.02, 0.02, 0.035);
  }

  private static final class RollingAveragePose2dLocal {
    private final int windowSize;
    private final ArrayDeque<Pose2d> poses = new ArrayDeque<>();
    private double sumX = 0.0;
    private double sumY = 0.0;
    private double sumCos = 0.0;
    private double sumSin = 0.0;

    private RollingAveragePose2dLocal(int windowSize) {
      this.windowSize = windowSize;
    }

    private void addPose(Pose2d pose) {
      poses.add(pose);
      sumX += pose.getX();
      sumY += pose.getY();
      sumCos += pose.getRotation().getCos();
      sumSin += pose.getRotation().getSin();

      if (poses.size() > windowSize) {
        Pose2d removed = poses.poll();
        sumX -= removed.getX();
        sumY -= removed.getY();
        sumCos -= removed.getRotation().getCos();
        sumSin -= removed.getRotation().getSin();
      }
    }

    private Pose2d getAveragePose() {
      if (poses.isEmpty()) {
        return new Pose2d();
      }
      int size = poses.size();
      double avgX = sumX / size;
      double avgY = sumY / size;
      double avgCos = sumCos / size;
      double avgSin = sumSin / size;
      double avgTheta = Math.atan2(avgSin, avgCos);
      return new Pose2d(avgX, avgY, new Rotation2d(avgTheta));
    }
  }
}
