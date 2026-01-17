package frc.robot.auto.constraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.auto.constraints.FieldZone.ZoneType;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

/**
 * Manager class for field constraint zones.
 * 
 * <p>
 * FieldConstraints validates robot positions and trajectories against
 * defined zones, enforcing legality during autonomous operation.
 * 
 * <p>
 * <b>Features:</b>
 * <ul>
 * <li>Zone registration and lookup</li>
 * <li>Alliance-aware zone mirroring</li>
 * <li>Position legality checking</li>
 * <li>Trajectory validation</li>
 * </ul>
 * 
 * <p>
 * <b>Usage:</b>
 * 
 * <pre>
 * FieldConstraints constraints = new FieldConstraints(16.54); // FRC field length
 * constraints.addZone(scoringZone);
 * constraints.addZone(restrictedZone);
 * 
 * if (constraints.isPositionLegal(robotPose)) {
 *     // Safe to drive here
 * }
 * </pre>
 */
public class FieldConstraints {

    /** Standard FRC field length in meters */
    public static final double FIELD_LENGTH = 16.54;

    /** Standard FRC field width in meters */
    public static final double FIELD_WIDTH = 8.21;

    /** All registered zones */
    private final List<FieldZone> zones = new ArrayList<>();

    /** Field length for mirroring calculations */
    private final double fieldLength;

    /** Robot footprint radius for collision checking */
    private double robotRadius = 0.45; // ~18 inch radius

    /**
     * Creates a FieldConstraints manager with standard field dimensions.
     */
    public FieldConstraints() {
        this(FIELD_LENGTH);
    }

    /**
     * Creates a FieldConstraints manager with custom field length.
     * 
     * @param fieldLength Field length in meters
     */
    public FieldConstraints(double fieldLength) {
        this.fieldLength = fieldLength;
    }

    /**
     * Adds a zone to the constraint system.
     * 
     * @param zone The zone to add
     */
    public void addZone(FieldZone zone) {
        zones.add(zone);
    }

    /**
     * Adds multiple zones to the constraint system.
     * 
     * @param zones The zones to add
     */
    public void addZones(FieldZone... zones) {
        for (FieldZone zone : zones) {
            addZone(zone);
        }
    }

    /**
     * Removes all registered zones.
     */
    public void clearZones() {
        zones.clear();
    }

    /**
     * Sets the robot radius for collision checking.
     * 
     * @param radius Robot footprint radius in meters
     */
    public void setRobotRadius(double radius) {
        this.robotRadius = radius;
    }

    /**
     * Checks if a position is legal (not in a restricted zone).
     * 
     * @param pose Robot pose to check
     * @return true if the position is legal
     */
    public boolean isPositionLegal(Pose2d pose) {
        return isPositionLegal(pose.getTranslation());
    }

    /**
     * Checks if a position is legal (not in a restricted zone).
     * 
     * @param position Position to check
     * @return true if the position is legal
     */
    public boolean isPositionLegal(Translation2d position) {
        // Check field boundaries
        if (!isWithinField(position)) {
            return false;
        }

        // Check restricted zones
        for (FieldZone zone : getZonesForAlliance()) {
            if (zone.getType() == ZoneType.RESTRICTED && zone.containsPoint(position)) {
                return false;
            }
        }

        return true;
    }

    /**
     * Checks if a position is within field boundaries.
     * 
     * @param position Position to check
     * @return true if within bounds
     */
    public boolean isWithinField(Translation2d position) {
        return position.getX() >= robotRadius &&
                position.getX() <= fieldLength - robotRadius &&
                position.getY() >= robotRadius &&
                position.getY() <= FIELD_WIDTH - robotRadius;
    }

    /**
     * Gets all zones of a specific type.
     * 
     * @param type Zone type to filter
     * @return List of matching zones
     */
    public List<FieldZone> getZonesByType(ZoneType type) {
        List<FieldZone> result = new ArrayList<>();
        for (FieldZone zone : getZonesForAlliance()) {
            if (zone.getType() == type) {
                result.add(zone);
            }
        }
        return result;
    }

    /**
     * Gets the zone at a specific position.
     * 
     * @param position Position to check
     * @return The first zone containing the position, or empty
     */
    public Optional<FieldZone> getZoneAt(Translation2d position) {
        for (FieldZone zone : getZonesForAlliance()) {
            if (zone.containsPoint(position)) {
                return Optional.of(zone);
            }
        }
        return Optional.empty();
    }

    /**
     * Checks if a position is within a scoring zone.
     * 
     * @param position Position to check
     * @return true if in a scoring zone
     */
    public boolean isInScoringZone(Translation2d position) {
        for (FieldZone zone : getZonesByType(ZoneType.SCORING)) {
            if (zone.containsPoint(position)) {
                return true;
            }
        }
        return false;
    }

    /**
     * Gets the distance to the nearest restricted zone.
     * 
     * @param position Current position
     * @return Distance in meters (negative if inside)
     */
    public double getDistanceToRestricted(Translation2d position) {
        double minDist = Double.MAX_VALUE;
        for (FieldZone zone : getZonesByType(ZoneType.RESTRICTED)) {
            double dist = zone.getDistanceToBoundary(position);
            if (dist < minDist) {
                minDist = dist;
            }
        }
        return minDist;
    }

    /**
     * Validates a trajectory by checking each point for legality.
     * 
     * @param waypoints List of trajectory waypoints
     * @return true if entire trajectory is legal
     */
    public boolean validateTrajectory(List<Translation2d> waypoints) {
        for (Translation2d point : waypoints) {
            if (!isPositionLegal(point)) {
                return false;
            }
        }
        return true;
    }

    /**
     * Gets zones with alliance-specific mirroring applied.
     * 
     * @return List of zones adjusted for current alliance
     */
    private List<FieldZone> getZonesForAlliance() {
        Optional<Alliance> alliance = DriverStation.getAlliance();
        boolean isRed = alliance.isPresent() && alliance.get() == Alliance.Red;

        List<FieldZone> result = new ArrayList<>();
        for (FieldZone zone : zones) {
            if (zone.isAllianceSpecific() && isRed) {
                result.add(zone.getMirrored(fieldLength));
            } else {
                result.add(zone);
            }
        }
        return result;
    }

    /**
     * Gets all registered zones (without alliance adjustment).
     * 
     * @return List of all zones
     */
    public List<FieldZone> getAllZones() {
        return new ArrayList<>(zones);
    }

    /**
     * Gets all restricted zones (for obstacle avoidance).
     * 
     * @return List of restricted zones
     */
    public List<FieldZone> getRestrictedZones() {
        return getZonesByType(ZoneType.RESTRICTED);
    }

    /**
     * Removes a zone by name.
     * 
     * @param name Zone name to remove
     */
    public void removeZone(String name) {
        zones.removeIf(zone -> zone.getName().equals(name));
    }

    /**
     * Creates a standard set of field boundary constraints.
     * 
     * @return A FieldConstraints with field boundary zone
     */
    public static FieldConstraints createStandard() {
        FieldConstraints constraints = new FieldConstraints();
        // Add standard field zones here based on game rules
        return constraints;
    }
}
