package frc.robot.Autos;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

public class vision {
    
    /**
     * Returns the field-relative Pose2d of the best detected game piece.
     * Returns null if no piece is visible.
     */
    public Pose2d getBestGamePiecePose() {
        // 1. Check if Limelight sees a target ("tv" > 0)
        boolean hasTarget = NetworkTableInstance.getDefault()
            .getTable("limelight").getEntry("tv").getDouble(0) == 1;

        if (!hasTarget) return null;

        // 2. Get the 3D translation of the target relative to the robot
        // This assumes your Limelight is configured for "Neural Detector" mode
        double[] targetPoseRobotSpace = NetworkTableInstance.getDefault()
            .getTable("limelight").getEntry("targetpose_robotspace").getDoubleArray(new double[6]);

        // x is forward/back, y is left/right in Limelight's coordinate system
        double forwardMeters = targetPoseRobotSpace[0];
        double sideMeters = targetPoseRobotSpace[1];

        // 3. Transform that into a Field-Relative Pose using the robot's current position
        Pose2d robotPose = RobotState.getDrive().getPose();
        
        // Convert the relative target position to a global field position
        Translation2d targetTranslation = robotPose.getTranslation().plus(
            new Translation2d(forwardMeters, sideMeters).rotateBy(robotPose.getRotation())
        );

        Pose2d finalTarget = new Pose2d(targetTranslation, robotPose.getRotation());
        
        Logger.recordOutput("Vision/TargetPose", finalTarget);
        return finalTarget;
    }
}