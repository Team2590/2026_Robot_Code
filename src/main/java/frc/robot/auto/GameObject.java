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
 * @param type       The classification of this game object
 * @param position   Field-relative position of the object
 * @param confidence Detection confidence from 0.0 to 1.0
 * @param timestamp  FPGA timestamp when this detection occurred
 */
public record GameObject(
        ObjectType type,
        Translation2d position,
        double confidence,
        double timestamp) {
    /**
     * Types of game objects that can be detected.
     * Extend this enum for game-specific objects.
     */
    public enum ObjectType {
        /** Generic game piece (e.g., ball, cube, cone) */
        GAME_PIECE,
        /** Fuel cell (2017/2020 style ball) */
        FUEL,
        /** Scoring target location */
        SCORING_TARGET,
        /** Robot (ally or opponent) */
        ROBOT,
        /** Unknown or unclassified object */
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
     * @param robotPosition The robot's current position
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
     * @param currentTime Current FPGA time
     * @param maxAge      Maximum age in seconds before considered stale
     * @return true if detection is fresh
     */
    public boolean isFresh(double currentTime, double maxAge) {
        return getAge(currentTime) <= maxAge;
    }

    /**
     * Checks if this detection meets a minimum confidence threshold.
     * 
     * @param threshold Minimum acceptable confidence (0.0 to 1.0)
     * @return true if confidence >= threshold
     */
    public boolean meetsConfidence(double threshold) {
        return confidence >= threshold;
    }
}
