package frc.robot.auto;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * Immutable data class representing a detected game object on the field.
 * 
 * <p>
 * GameObjects are detected by vision systems and tracked by the WorldModel.
 * Each object has a type, position, confidence score, and timestamp.
 * 
 * @param type
 * @param position
 * @param confidence
 * @param timestamp
 */
public record GameObject(
        ObjectType type,
        Translation2d position,
        double confidence,
        double timestamp) {
    public enum ObjectType {
        GAME_PIECE,
        FUEL,
        SCORING_TARGET,
        ROBOT,
        UNKNOWN
    }

    /**
     * Calculates the distance from a robot pose to this object.
     * 
     * @param robotPose The robot's current pose
     * @return Distance in meters
     */
    public double getDistanceFrom(Pose2d robotPose) {
        return robotPose.getTranslation().getDistance(position);
    }

    /**
     * Calculates the distance from the robot to this object.
     * 
     * @param robotPosition
     * @return Distance in meters
     */
    public double getDistanceFrom(Translation2d robotPosition) {
        return robotPosition.getDistance(position);
    }

    /**
     * Gets the age of this detection in seconds.
     * 
     * @param currentTime Current FPGA time
     * @return Age in seconds
     */
    public double getAge(double currentTime) {
        return currentTime - timestamp;
    }

    /**
     * Checks if this detection is still considered fresh.
     * 
     * @param currentTime
     * @param maxAge
     * @return true if detection is fresh
     */
    public boolean isFresh(double currentTime, double maxAge) {
        return getAge(currentTime) <= maxAge;
    }

    /**
     * Checks if this detection meets a minimum confidence threshold.
     * 
     * @param threshold
     * @return true if confidence >= threshold
     */
    public boolean meetsConfidence(double threshold) {
        return confidence >= threshold;
    }
}
