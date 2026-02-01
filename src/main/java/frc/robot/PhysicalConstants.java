package frc.robot;

import edu.wpi.first.math.util.Units;

public class PhysicalConstants {
  public static final double FIELD_WIDTH = Units.inchesToMeters(323.61);
  public static final double FIELD_LENGTH = Units.inchesToMeters(651.22);
  public static final double FIELD_COR = Math.sqrt(22 / 51.5);

  public static final double ROBOT_WIDTH = Units.inchesToMeters(30.0);
  public static final double ROBOT_LENGTH = Units.inchesToMeters(25.0);
  public static final double BUMPER_HEIGHT = Units.inchesToMeters(5.0);
  public static final double BUMPER_THICKNESS = Units.inchesToMeters(3);
  public static final double ROBOT_COR = 0.1;

  public static final double INTAKE_HEIGHT = Units.inchesToMeters(14.0);
  public static final double INTAKE_WIDTH = Units.inchesToMeters(25.0);
  public static final double INTAKE_DISTANCE_FROM_BUMPER = Units.inchesToMeters(7.0);
}
