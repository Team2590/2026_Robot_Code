package frc.robot;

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
  public static final Mode currentMode = RobotBase.isReal() ? Mode.MEDUSA : simMode;

  public static enum Mode {
    SIM,
    MARVIN,
    MILANO,
    MEDUSA,
    REPLAY,
  }

  public static final double SIM_UPDATE_PERIOD = 0.02;

  public final class IntakeArm0ConstantsMilano {
    public static final double INTAKE_HOME_POS = 0;
    public static final double INTAKE_DOWN_POS = 68;
  }

  public final class IntakeArm1ConstantsMilano {
    public static final double INTAKE_HOME_POS = 0;
    public static final double INTAKE_DOWN_POS = 30;
  }

  public final class Intake0ConstantsMilano {
    public static final double INTAKE_VOLTAGE = -10;
  }

  public final class Intake1ConstantsMilano {
    public static final double INTAKE_VOLTAGE = 6;
  }

  public final class SpindexerConstants {
    public static final double SPINDEXER_VOLTAGE = 12;

    public static final double SPINDEXER_DEJAM_VOLTAGE = -1;
    public static final double DEJAM_CURRENT_THRESHOLD_AMPS = 10;
    public static final double DEJAM_OVERCURRENT_TIME_SEC = 0.25;
    public static final double DEJAM_RUN_TIME_SEC = 0.25;
  }

  public final class FeederConstants {
    public static final double FEEDER_VOLTAGE = 12;
    public static final double FEEDER_DEJAM_VOLTAGE = -1;
  }

  public final class TurretConstants {
    public static final double TURRET_CLOCKWISE_LIMIT = 270;
    public static final double TURRET_COUNTER_CLOCKWISE_LIMIT = 135;
    public static final double CLOSE_THRESHOLD = 150;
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
}
