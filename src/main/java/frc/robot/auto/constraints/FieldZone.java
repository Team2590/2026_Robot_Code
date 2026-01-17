package frc.robot.auto.constraints;

import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;

/**
 * Represents a polygon-based zone on the field.
 * 
 * <p>
 * FieldZones define areas where the robot may or may not be allowed
 * to enter during autonomous. Zones are defined by vertices forming a
 * closed polygon.
 * 
 * <p>
 * <b>Common Use Cases:</b>
 * <ul>
 * <li>Opponent protected zones</li>
 * <li>Loading station safe areas</li>
 * <li>Scoring zones</li>
 * <li>Keep-out areas</li>
 * </ul>
 * 
 * <p>
 * <b>Example:</b>
 * 
 * <pre>
 * // Define a rectangular scoring zone
 * FieldZone scoringZone = new FieldZone("Scoring", ZoneType.SCORING,
 *         new Translation2d(0, 0),
 *         new Translation2d(2, 0),
 *         new Translation2d(2, 3),
 *         new Translation2d(0, 3));
 * 
 * if (scoringZone.containsPoint(robotPose.getTranslation())) {
 *     // Robot is in scoring zone
 * }
 * </pre>
 */
public class FieldZone {

    /**
     * Types of field zones for different constraint behaviors.
     */
    public enum ZoneType {
        /** Areas where scoring is valid */
        SCORING,
        /** Areas for acquiring game pieces */
        ACQUISITION,
        /** Keep-out zones (opponent protected areas) */
        RESTRICTED,
        /** Safe zones (human player stations) */
        SAFE,
        /** General navigable area */
        NAVIGATION,
        /** Start/staging area */
        STARTING
    }

    /** Human-readable name for logging */
    private final String name;

    /** Type of this zone */
    private final ZoneType type;

    /** Vertices defining the polygon boundary */
    private final List<Translation2d> vertices;

    /** Whether this zone is an alliance-specific zone */
    private final boolean allianceSpecific;

    /**
     * Creates a FieldZone with the specified vertices.
     * 
     * @param name     Human-readable zone name
     * @param type     The type of zone
     * @param vertices Polygon vertices (at least 3 required)
     */
    public FieldZone(String name, ZoneType type, Translation2d... vertices) {
        this(name, type, false, vertices);
    }

    /**
     * Creates a FieldZone with alliance-specific flag.
     * 
     * @param name             Human-readable zone name
     * @param type             The type of zone
     * @param allianceSpecific Whether zone coordinates flip for alliance
     * @param vertices         Polygon vertices (at least 3 required)
     */
    public FieldZone(String name, ZoneType type, boolean allianceSpecific, Translation2d... vertices) {
        if (vertices.length < 3) {
            throw new IllegalArgumentException("FieldZone requires at least 3 vertices");
        }

        this.name = name;
        this.type = type;
        this.allianceSpecific = allianceSpecific;
        this.vertices = new ArrayList<>();
        for (Translation2d v : vertices) {
            this.vertices.add(v);
        }
    }

    /**
     * Checks if a point is inside this zone using ray casting algorithm.
     * 
     * @param point The point to test
     * @return true if the point is inside the polygon
     */
    public boolean containsPoint(Translation2d point) {
        return containsPoint(point.getX(), point.getY());
    }

    /**
     * Checks if a point is inside this zone using ray casting algorithm.
     * 
     * @param x X coordinate
     * @param y Y coordinate
     * @return true if the point is inside the polygon
     */
    public boolean containsPoint(double x, double y) {
        int n = vertices.size();
        boolean inside = false;

        for (int i = 0, j = n - 1; i < n; j = i++) {
            Translation2d vi = vertices.get(i);
            Translation2d vj = vertices.get(j);

            if ((vi.getY() > y) != (vj.getY() > y) &&
                    (x < (vj.getX() - vi.getX()) * (y - vi.getY()) / (vj.getY() - vi.getY()) + vi.getX())) {
                inside = !inside;
            }
        }

        return inside;
    }

    /**
     * Gets the center point of this zone.
     * 
     * @return Centroid of the polygon
     */
    public Translation2d getCenter() {
        double sumX = 0;
        double sumY = 0;
        for (Translation2d v : vertices) {
            sumX += v.getX();
            sumY += v.getY();
        }
        return new Translation2d(sumX / vertices.size(), sumY / vertices.size());
    }

    /**
     * Gets the minimum distance from a point to this zone's boundary.
     * 
     * @param point The point to measure from
     * @return Distance to nearest edge (negative if inside)
     */
    public double getDistanceToBoundary(Translation2d point) {
        double minDist = Double.MAX_VALUE;
        int n = vertices.size();

        for (int i = 0; i < n; i++) {
            Translation2d v1 = vertices.get(i);
            Translation2d v2 = vertices.get((i + 1) % n);

            double dist = pointToLineDistance(point, v1, v2);
            minDist = Math.min(minDist, dist);
        }

        return containsPoint(point) ? -minDist : minDist;
    }

    /**
     * Calculates the distance from a point to a line segment.
     */
    private double pointToLineDistance(Translation2d point, Translation2d lineStart, Translation2d lineEnd) {
        double dx = lineEnd.getX() - lineStart.getX();
        double dy = lineEnd.getY() - lineStart.getY();

        double lengthSquared = dx * dx + dy * dy;
        if (lengthSquared == 0) {
            return point.getDistance(lineStart);
        }

        double t = Math.max(0, Math.min(1,
                ((point.getX() - lineStart.getX()) * dx + (point.getY() - lineStart.getY()) * dy) / lengthSquared));

        Translation2d projection = new Translation2d(
                lineStart.getX() + t * dx,
                lineStart.getY() + t * dy);

        return point.getDistance(projection);
    }

    /**
     * Gets this zone mirrored for the opposite alliance.
     * 
     * @param fieldLength The total field length in meters
     * @return A new FieldZone mirrored across the field center
     */
    public FieldZone getMirrored(double fieldLength) {
        Translation2d[] mirrored = new Translation2d[vertices.size()];
        for (int i = 0; i < vertices.size(); i++) {
            Translation2d v = vertices.get(i);
            mirrored[i] = new Translation2d(fieldLength - v.getX(), v.getY());
        }
        return new FieldZone(name + "_mirrored", type, allianceSpecific, mirrored);
    }

    // Getters

    public String getName() {
        return name;
    }

    public ZoneType getType() {
        return type;
    }

    public List<Translation2d> getVertices() {
        return new ArrayList<>(vertices);
    }

    public boolean isAllianceSpecific() {
        return allianceSpecific;
    }

    /**
     * Gets the distance from a point to this zone's center.
     * 
     * @param point The point to measure from
     * @return Distance in meters
     */
    public double distanceTo(Translation2d point) {
        return point.getDistance(getCenter());
    }

    @Override
    public String toString() {
        return String.format("FieldZone[%s, %s, %d vertices]", name, type, vertices.size());
    }

    /**
     * Creates a rectangular zone.
     * 
     * @param name   Zone name
     * @param type   Zone type
     * @param x      Left edge X coordinate
     * @param y      Bottom edge Y coordinate
     * @param width  Width in meters
     * @param height Height in meters
     * @return A rectangular FieldZone
     */
    public static FieldZone createRect(String name, ZoneType type, double x, double y, double width, double height) {
        return new FieldZone(name, type,
                new Translation2d(x, y),
                new Translation2d(x + width, y),
                new Translation2d(x + width, y + height),
                new Translation2d(x, y + height));
    }
}
