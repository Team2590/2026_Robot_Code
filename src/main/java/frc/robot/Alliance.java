package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;

/**
 * Field data and transforms that depend on the driver-station alliance.
 *
 * <p>Red and blue are defined with named options, in the style of Go's functional options. Callers
 * use the static methods, which read the driver station on every call. An unassigned alliance is
 * treated as blue, matching PathPlanner. Omitting {@code withMirroredField} leaves paths and
 * driver heading unchanged.
 */
public final class Alliance {
  private static final Alliance RED =
      define(
          withHub(new Translation2d(FieldConstants.Red.HUB_CENTER_X, FieldConstants.Red.HUB_CENTER_Y)),
          withDepot(new Pose2d(FieldConstants.Red.DEPOT_X, FieldConstants.Red.DEPOT_Y, new Rotation2d())),
          withOutpost(
              new Pose2d(FieldConstants.Red.OUTPOST_X, FieldConstants.Red.OUTPOST_Y, new Rotation2d())),
          withShootLeft(FieldConstants.SHOOT_POSE_LEFT_RED),
          withShootRight(FieldConstants.SHOOT_POSE_RIGHT_RED),
          withShootMiddle(FieldConstants.SHOOT_POSE_MIDDLE_RED),
          withMirroredField());

  private static final Alliance BLUE =
      define(
          withHub(
              new Translation2d(FieldConstants.Blue.HUB_CENTER_X, FieldConstants.Blue.HUB_CENTER_Y)),
          withDepot(
              new Pose2d(FieldConstants.Blue.DEPOT_X, FieldConstants.Blue.DEPOT_Y, new Rotation2d())),
          withOutpost(
              new Pose2d(
                  FieldConstants.Blue.OUTPOST_X, FieldConstants.Blue.OUTPOST_Y, new Rotation2d())),
          withShootLeft(FieldConstants.SHOOT_POSE_LEFT_BLUE),
          withShootRight(FieldConstants.SHOOT_POSE_RIGHT_BLUE),
          withShootMiddle(FieldConstants.SHOOT_POSE_MIDDLE_BLUE));

  private Translation2d hub;
  private Pose2d depot;
  private Pose2d outpost;
  private Pose2d shootLeft;
  private Pose2d shootRight;
  private Pose2d shootMiddle;
  private Rotation2d driverHeadingOffset = new Rotation2d();
  private boolean mirrorsField;

  private Alliance() {}

  @FunctionalInterface
  private interface Option {
    void apply(Alliance alliance);
  }

  private static Alliance define(Option... options) {
    Alliance alliance = new Alliance();
    for (Option option : options) {
      option.apply(alliance);
    }
    return alliance;
  }

  private static Option withHub(Translation2d hub) {
    return alliance -> alliance.hub = hub;
  }

  private static Option withDepot(Pose2d depot) {
    return alliance -> alliance.depot = depot;
  }

  private static Option withOutpost(Pose2d outpost) {
    return alliance -> alliance.outpost = outpost;
  }

  private static Option withShootLeft(Pose2d shootLeft) {
    return alliance -> alliance.shootLeft = shootLeft;
  }

  private static Option withShootRight(Pose2d shootRight) {
    return alliance -> alliance.shootRight = shootRight;
  }

  private static Option withShootMiddle(Pose2d shootMiddle) {
    return alliance -> alliance.shootMiddle = shootMiddle;
  }

  /** Flips blue-authored paths and rotates field-oriented driving by π. */
  private static Option withMirroredField() {
    return alliance -> {
      alliance.mirrorsField = true;
      alliance.driverHeadingOffset = Rotation2d.kPi;
    };
  }

  public static Translation2d hub() {
    return current().hub;
  }

  public static Pose2d depot() {
    return current().depot;
  }

  public static Pose2d outpost() {
    return current().outpost;
  }

  public static Pose2d shootLeft() {
    return current().shootLeft;
  }

  public static Pose2d shootRight() {
    return current().shootRight;
  }

  public static Pose2d shootMiddle() {
    return current().shootMiddle;
  }

  /** Heading passed to field-relative drive. Red is rotated by π so the driver faces downfield. */
  public static Rotation2d driverHeading(Rotation2d robotHeading) {
    return robotHeading.plus(current().driverHeadingOffset);
  }

  /** Maps a blue-authored pose onto the current alliance. Blue returns the pose unchanged. */
  public static Pose2d apply(Pose2d bluePose) {
    if (!current().mirrorsField) {
      return bluePose;
    }
    return new Pose2d(
        PhysicalConstants.FIELD_LENGTH - bluePose.getX(),
        PhysicalConstants.FIELD_WIDTH - bluePose.getY(),
        bluePose.getRotation().minus(Rotation2d.kPi));
  }

  /** Mirror flag for PathPlanner and Choreo, which take a boolean instead of a pose. */
  public static boolean mirrorsPaths() {
    return current().mirrorsField;
  }

  private static Alliance current() {
    return DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
            == DriverStation.Alliance.Red
        ? RED
        : BLUE;
  }
}
