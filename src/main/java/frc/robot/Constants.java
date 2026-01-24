// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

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
public final class Constants {
  public static final Mode currentMode = RobotBase.isReal() ? Mode.MARVIN : Mode.SIM;

  public static enum Mode {
    SIM,
    MARVIN,
    MILANO,
  }

  public static boolean tuningMode = false;

  /** Physical constants related to robot dimensions, mass, geometry, and mechanical properties */
  public static final class PhysicalConstants {
    // Robot physical properties
    public static final double ROBOT_MASS_KG = 74.088;
    public static final double ROBOT_MOI = 6.883;
    public static final double WHEEL_COF = 1.2;
    
    // Module configuration
    public static final int MODULE_COUNT = 4;
    
    // Component poses (meters) - [0] tower || [1] turret
    public static final double TOWER_POSE_X = 0.0;
    public static final double TOWER_POSE_Y = -0.15;
    public static final double TOWER_POSE_Z = 0.17;
    public static final double TURRET_POSE_X = 0.07;
    public static final double TURRET_POSE_Y = -0.34;
    public static final double TURRET_POSE_Z = 0.17;
    
    // Intake arm positions (rotations)
    public static final double INTAKE_HOME_POS = 0.0;
    public static final double INTAKE_DOWN_POS = 0.0;
    
    // Simulation motor counts
    public static final int SIM_MOTOR_COUNT = 1;
    
    // Flywheel simulation properties
    public static final double FLYWHEEL_SIM_REDUCTION = 1.0;
    public static final double FLYWHEEL_SIM_INERTIA = 0.01;
    
    // Simulation gear ratios and inertia (used in RobotState)
    public static final double SIM_GEAR_RATIO = 1.0;
    public static final double SIM_INERTIA = 1.0;
    
    // Module simulation gearbox motor count
    public static final int MODULE_SIM_GEARBOX_MOTOR_COUNT = 1;
    
    // Math constants
    public static final double PI = Math.PI;
    public static final double NEGATIVE_PI = -Math.PI;
  }

  /** Electrical constants related to voltages, currents, CAN IDs, and joystick IDs */
  public static final class ElectricalConstants {
    // Battery/system voltages
    public static final double BATTERY_VOLTAGE = 12.0;
    public static final double MAX_VOLTAGE = 12.0;
    public static final double MIN_VOLTAGE = -12.0;
    public static final double FLYWHEEL_MIN_VOLTAGE = 0.0;
    
    // Motor voltages
    public static final double INTAKE_VOLTAGE = 3.0;
    public static final double SPINDEXER_VOLTAGE = 3.0;
    
    // Joystick IDs
    public static final int LEFT_JOYSTICK_ID = 0;
    public static final int RIGHT_JOYSTICK_ID = 1;
    
    // Button IDs
    public static final int BUTTON_1 = 1;
    public static final int BUTTON_2 = 2;
    public static final int BUTTON_3 = 3;
    
    // CAN bus utilization optimization
    public static final int BUS_UTILIZATION_MIN = 0;
    public static final int BUS_UTILIZATION_MAX = 1;
  }

  /** Control constants related to PID gains, update periods, motion magic, and control parameters */
  public static final class ControlConstants {
    // Simulation update periods
    public static final double SIM_UPDATE_PERIOD = 0.02;
    public static final double HOOD_SIM_UPDATE_PERIOD = 0.25;
    
    // Drive module simulation PID gains
    public static final double DRIVE_KP = 0.05;
    public static final double DRIVE_KD = 0.0;
    public static final double DRIVE_KS = 0.0;
    public static final double DRIVE_KV_ROT = 0.91035; // (volt * secs) / rotation
    public static final double TURN_KP = 8.0;
    public static final double TURN_KD = 0.0;
    
    // Flywheel simulation PID gains
    public static final double FLYWHEEL_SIM_KP = 1.0;
    public static final double FLYWHEEL_SIM_KI = 0.0;
    public static final double FLYWHEEL_SIM_KD = 0.0;
    
    // Flywheel RPM constants
    public static final double FLYWHEEL_MAX_RPM = 6000.0;
    public static final double FLYWHEEL_TEST_RPM = 3000.0;
    public static final double FLYWHEEL_STOP_RPM = 0.0;
    
    // Default tunable number values for Flywheel
    public static final double FLYWHEEL_DEFAULT_KS = 0.0;
    public static final double FLYWHEEL_DEFAULT_KV = 0.0;
    public static final double FLYWHEEL_DEFAULT_KG = 0.0;
    public static final double FLYWHEEL_DEFAULT_KP = 10.0;
    public static final double FLYWHEEL_DEFAULT_KI = 0.0;
    public static final double FLYWHEEL_DEFAULT_KD = 0.0;
    public static final double FLYWHEEL_DEFAULT_CRUISE_VELOCITY = 3000.0;
    public static final double FLYWHEEL_DEFAULT_ACCELERATION = 150.0;
    public static final double FLYWHEEL_DEFAULT_JERK = 1500.0;
    
    // Default tunable number values for Turret
    public static final double TURRET_DEFAULT_KS = 0.0;
    public static final double TURRET_DEFAULT_KV = 0.0;
    public static final double TURRET_DEFAULT_KP = 10.0;
    public static final double TURRET_DEFAULT_KI = 0.0;
    public static final double TURRET_DEFAULT_KD = 0.0;
    public static final double TURRET_DEFAULT_CRUISE_VELOCITY = 3000.0;
    public static final double TURRET_DEFAULT_ACCELERATION = 150.0;
    public static final double TURRET_DEFAULT_JERK = 1500.0;
    
    // Closed loop ramp periods
    public static final double CLOSED_LOOP_RAMP_PERIOD = 0.05;
    
    // Status signal update frequencies
    public static final double STATUS_SIGNAL_UPDATE_FREQUENCY_HZ = 50.0;
    
    // Drive to pose constraints scalers
    public static final double DRIVE_TO_POSE_MAX_VELOCITY_SCALER = 0.5;
    public static final double DRIVE_TO_POSE_MAX_ACCELERATION_SCALER = 0.5;
    public static final double DRIVE_TO_POSE_MAX_ANGULAR_VELOCITY_SCALER = 0.5;
    public static final double DRIVE_TO_POSE_MAX_ANGULAR_ACCELERATION_SCALER = 0.5;
    
    // Chassis speeds discretization
    public static final double CHASSIS_SPEEDS_DISCRETIZATION_PERIOD = 0.02;
    
    // SysId timeout
    public static final double SYSID_TIMEOUT_SECONDS = 1.0;
    public static final double SYSID_INITIAL_OUTPUT = 0.0;
    
    // Simulation temperature (room temperature)
    public static final double SIM_ROOM_TEMPERATURE_CELSIUS = 25.0;
    
    // Reset positions
    public static final double RESET_POSITION = 0.0;
    public static final double RESET_VELOCITY = 0.0;
    
    // Module average calculation
    public static final double MODULE_AVERAGE_DIVISOR = 4.0;
  }

  // Legacy constants for backwards compatibility (deprecated - use new categories)
  @Deprecated
  public final class IntakeArm0ConstantsMilano {
    public static final double INTAKE_HOME_POS = PhysicalConstants.INTAKE_HOME_POS;
    public static final double INTAKE_DOWN_POS = PhysicalConstants.INTAKE_DOWN_POS;
  }

  @Deprecated
  public final class IntakeArm1ConstantsMilano {
    public static final double INTAKE_HOME_POS = PhysicalConstants.INTAKE_HOME_POS;
    public static final double INTAKE_DOWN_POS = PhysicalConstants.INTAKE_DOWN_POS;
  }

  @Deprecated
  public final class Intake0ConstantsMilano {
    public static final double INTAKE_VOLTAGE = ElectricalConstants.INTAKE_VOLTAGE;
  }

  @Deprecated
  public final class Intake1ConstantsMilano {
    public static final double INTAKE_VOLTAGE = ElectricalConstants.INTAKE_VOLTAGE;
  }

  @Deprecated
  public final class SpindexerConstants {
    public static final double SPINDEXER_VOLTAGE = ElectricalConstants.SPINDEXER_VOLTAGE;
  }
}
