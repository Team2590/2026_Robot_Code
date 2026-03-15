package frc.robot.subsystems.localization;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.RobotController;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;
import org.littletonrobotics.junction.Logger;

public class LocalizationIOQuestNav implements LocalizationIO {
  private final QuestNav questNav;
  private final String name;

  private Pose2d robotPose = new Pose2d();
  private final Transform2d robotToQuest2d = new Transform2d(
      LocalizationConstants.robotToQuest.getX(),
      LocalizationConstants.robotToQuest.getY(),
      new Rotation2d(LocalizationConstants.robotToQuest.getRotation().getZ()));

  private static final double TILT_THRESHOLD_RAD = Math.toRadians(10);
  private boolean questInvalid = false;

  private final NetworkTable nt4Table = NetworkTableInstance.getDefault().getTable("questnav");
  private final IntegerSubscriber questMiso = nt4Table.getIntegerTopic("miso").subscribe(0);
  private final IntegerPublisher questMosi = nt4Table.getIntegerTopic("mosi").publish();
  private final DoubleSubscriber questBatteryPercent =
      nt4Table.getDoubleTopic("batteryPercent").subscribe(0.0);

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
    inputs.connected = questNav.isConnected() && questNav.isTracking();
    inputs.poseObservations = new PoseObservation[0];
    inputs.tagIds = new int[0];

    if (inputs.connected) {
      PoseFrame[] poseFrames = questNav.getAllUnreadPoseFrames();
      if (poseFrames.length > 0) {
        Pose3d latestQuestPose3d = poseFrames[poseFrames.length - 1].questPose3d();
        double pitch = Math.abs(latestQuestPose3d.getRotation().getY());
        questInvalid = pitch > TILT_THRESHOLD_RAD;

        Pose2d questPose = latestQuestPose3d.toPose2d();
        robotPose = questPose.plus(robotToQuest2d.inverse());

        Logger.recordOutput("Localization/questPose", questPose);
        Logger.recordOutput("Localization/robotPoseViaQuest", robotPose);
      }
    }
    cleanUpQuestNavMessages();
  }

  /** Latest robot pose from Quest (field frame). */
  public Pose2d getRobotPose() {
    return robotPose;
  }

  public boolean isConnected() {
    return ((RobotController.getFPGATime() - questBatteryPercent.getLastChange()) / 1000.0) < 30.0;
  }

  public boolean isQuestInvalid() {
    return questInvalid;
  }

  public double getBatteryPercent() {
    return questBatteryPercent.get();
  }

  public void resetPose() {
    questNav.setPose(new Pose3d());
  }

  /** Sets Quest to the given field-frame robot pose. No robotToQuest offset applied here. */
  public void resetPose(Pose3d robotPose) {
    questNav.setPose(robotPose);
  }

  private void cleanUpQuestNavMessages() {
    if (questMiso.get() == 99) {
      questMosi.set(0);
    }
  }
}
