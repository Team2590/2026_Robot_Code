// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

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
public final class Constants {
  public static final Mode currentMode = RobotBase.isReal() ? Mode.MARVIN : Mode.SIM;

  public static enum Mode {
    SIM,
    MARVIN,
    MILANO,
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
    public static final double INTAKE_VOLTAGE = 3;
  }

  public final class SpindexerConstants {
    public static final double SPINDEXER_VOLTAGE = 3;
  }

  public static boolean tuningMode = false;

  public static class DriveToPoseStraight {

    public static double maxVelocityMPS = 3;
    public static double maxAngularVelocityRadPerSec = 6;

    public static class XController {
      public static double kP = 2.25;
      public static double kD = 0;
      public static double tolerance = 0.01; // ~.4 inches
    }

    public static class YController {
      public static double kP = 2.25;
      public static double kD = 0;
      public static double tolerance = 0.01;
    }

    public static class ThetaController {
      public static double kP = 3.5;
      public static double kD = 0;
      public static double tolerance = Units.degreesToRadians(1.0);
    }
  }
}
