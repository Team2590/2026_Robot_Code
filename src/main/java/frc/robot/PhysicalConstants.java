package frc.robot;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.math.geometry.Translation2d;

public class PhysicalConstants {
  public static final double ROBOT_WIDTH = Units.inchesToMeters(30.0);
  public static final double ROBOT_LENGTH = Units.inchesToMeters(25.0);
  public static final double BUMPER_HEIGHT = Units.inchesToMeters(5.0);
  public static final double BUMPER_THICKNESS = Units.inchesToMeters(3);
  public static final double ROBOT_COR = 0.1;

  public static final double FIELD_LENGTH = 16.54;
  public static final double FIELD_WIDTH = 8.21;
  public static final double ROBOT_MASS_KG = 74.088;
  public static final double ROBOT_MOI = 6.883;
  public static final double DEFAULT_WHEEL_COF = 1.2;

  public static final double INTAKE_HEIGHT = Units.inchesToMeters(14.0);
  public static final double INTAKE_WIDTH = Units.inchesToMeters(25.0);
  public static final double INTAKE_DISTANCE_FROM_BUMPER = Units.inchesToMeters(7.0);

  public static final double HOOD_MIN = 15.0;
  public static final double HOOD_MAX = 41.0;
  public static final Translation2d ROBOT_TO_TURRET = new Translation2d(Units.inchesToMeters(7), 0.0);
}
