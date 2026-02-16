package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

public class FuelDetectionConstants {
    public static final double ROBOT_AVERAGE_SPEED_METERS_PER_SECOND = 3.0;
    public static final double INTAKE_SPEED_PIECES_PER_SECOND = 2.0;

    private static final double CAMERA_HEIGHT_METERS = 0.5;

    /**
     * Transform from the robot's center to the left fuel-detecting camera.
     * This camera is 12 inches to the left and pointing 90 degrees to the left.
     */
    public static final Transform3d robotToLeftFuelCam = 
        new Transform3d(
            new Translation3d(0, Units.inchesToMeters(12), CAMERA_HEIGHT_METERS), 
            new Rotation3d(0, 0, Math.toRadians(90)));

    /**
     * Transform from the robot's center to the right fuel-detecting camera.
     * This camera is 12 inches to the right and pointing 90 degrees to the right.
     */
    public static final Transform3d robotToRightFuelCam = 
        new Transform3d(
            new Translation3d(0, -Units.inchesToMeters(12), CAMERA_HEIGHT_METERS), 
            new Rotation3d(0, 0, Math.toRadians(-90)));
}
