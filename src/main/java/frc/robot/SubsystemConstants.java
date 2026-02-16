package frc.robot;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class SubsystemConstants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.MARVIN : simMode;

  public static enum Mode {
    SIM,
    MARVIN,
    MILANO,
    REPLAY,
  }

  public static final double SIM_UPDATE_PERIOD = 0.02;

  public final class IntakeArm0ConstantsMilano {
    public static final double INTAKE_HOME_POS = 0;
    public static final double INTAKE_DOWN_POS = 0;
  }

  public final class IntakeArm1ConstantsMilano {
    public static final double INTAKE_HOME_POS = 0;
    public static final double INTAKE_DOWN_POS = 0;
  }

  public final class Intake0ConstantsMilano {
    public static final double INTAKE_VOLTAGE = 3;
  }

  public final class Intake1ConstantsMilano {
    public static final double INTAKE_VOLTAGE = 6;
  }

  public final class SpindexerConstants {
    public static final double SPINDEXER_VOLTAGE = 6;
  }

  public final class FeederConstants {
    public static final double FEEDER_VOLTAGE = 6;
  }

  public static final class ClimbConstants {
    public static final double kS = 0.0;
    public static final double kV = 0.0;
    public static final double kP = 10.0;
    public static final double kI = 0.0;
    public static final double kD = 0.0;

    public static final double cruiseVelocity = 3000.0;
    public static final double acceleration = 150.0;
    public static final double jerk = 1500.0;

    public static final double statusHz = 50.0;
    public static final double closedLoopRampSec = 0.05;
    public static final int busUtilMin = 0;
    public static final int busUtilMax = 1;
  }

  public static boolean tuningMode = false;

  public static class DriveToPoseStraight {

    public static double maxVelocityMPS = 4.5;
    public static double maxAngularVelocityRadPerSec = 8;

    public static class XController {
      public static double kP = 4.0;
      public static double kD = 0;
      public static double tolerance = 0.02;
    }

    public static class YController {
      public static double kP = 4.0;
      public static double kD = 0;
      public static double tolerance = 0.02;
    }

    public static class ThetaController {
      public static double kP = 5.0;
      public static double kD = 0;
      public static double tolerance = Units.degreesToRadians(2.0);
    }
  }
}
