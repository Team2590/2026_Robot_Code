package frc.robot.util;

import edu.wpi.first.math.util.Units;

public class FuelConstants {
    // Fuel properties
    public static final double FUEL_DIAMETER = Units.inchesToMeters(5.91);
    public static final double FUEL_RADIUS = FUEL_DIAMETER / 2.0;
    public static final double FUEL_MASS = 0.203; // kg
    public static final double AIR_DENSITY = 1.2;
    public static final double GRAVITY = 9.81;
    public static final double KINEMATIC_VISCOSITY = 1.5e-5;
    public static final double CROSS_SECTIONAL_AREA = Math.PI * FUEL_RADIUS * FUEL_RADIUS;
    
    // Flight physics
    public static final double MAGNUS_CONSTANT = 1.0;
    public static final double FLYWHEEL_DIAMETER = Units.inchesToMeters(2.0);
    public static final double FLYWHEEL_EFFICIENCY = 0.75;
    public static final double INITIAL_SPIN_RATE = 100.0;
    public static final double SPIN_DECAY_COEFFICIENT = 0.01;
    
    // Launcher position
    public static final double LAUNCHER_X_OFFSET = 0.35;
    public static final double LAUNCHER_Y_OFFSET = 0.0;
    public static final double LAUNCHER_Z_OFFSET = 0.8;
    
    // Hub properties
    public static final double HUB_SIZE = Units.inchesToMeters(47.0);
    public static final double HUB_OPENING_SIZE = Units.inchesToMeters(41.7);
    public static final double HUB_OPENING_HEIGHT = Units.inchesToMeters(72.0);
    public static final double HUB_DISTANCE_FROM_WALL = Units.inchesToMeters(158.6);
    public static final double RESTITUTION_COEFFICIENT = 0.515;
    public static final double SIDE = 1.2;
    public static final double NET_HEIGHT_MAX = 3.057;
    public static final double NET_HEIGHT_MIN = 1.5;
    public static final double NET_OFFSET = SIDE / 2 + 0.261;
    public static final double NET_WIDTH = 1.484;
    
    // Field properties
    public static final double FIELD_WIDTH = Units.inchesToMeters(323.61);
    public static final double FIELD_LENGTH = Units.inchesToMeters(651.22);
    public static final double FIELD_COR = Math.sqrt(22 / 51.5); // coefficient of restitution with field
    
    // Robot properties
    public static final double ROBOT_WIDTH = Units.inchesToMeters(36.0);
    public static final double ROBOT_LENGTH = Units.inchesToMeters(36.0);
    public static final double BUMPER_HEIGHT = Units.inchesToMeters(12.0);
    public static final double ROBOT_COR = 0.1; // coefficient of restitution with robot
    
    // Intake zones (relative to robot center, left and right sides)
    // Left side (positive Y)
    public static final double INTAKE_Y_MIN_LEFT = Units.inchesToMeters(14.0);
    public static final double INTAKE_Y_MAX_LEFT = Units.inchesToMeters(20.0);
    public static final double INTAKE_X_MIN_LEFT = Units.inchesToMeters(-18.0);
    public static final double INTAKE_X_MAX_LEFT = Units.inchesToMeters(18.0);
    // Right side (negative Y)
    public static final double INTAKE_Y_MIN_RIGHT = Units.inchesToMeters(-20.0);
    public static final double INTAKE_Y_MAX_RIGHT = Units.inchesToMeters(-14.0);
    public static final double INTAKE_X_MIN_RIGHT = Units.inchesToMeters(-18.0);
    public static final double INTAKE_X_MAX_RIGHT = Units.inchesToMeters(18.0);
}