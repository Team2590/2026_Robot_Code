package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.FieldConstants;
import frc.robot.RobotState;
import java.awt.geom.Line2D;
import java.awt.geom.PathIterator;
import java.util.List;
import org.littletonrobotics.junction.Logger;

public class RobotZone {
    public static enum Zones {
        ALLIANCE,
        DEPOT,
        OUTPOST,
        BLOCKED,
        TRENCH,
        HUB
    }

    // Trench X marks
    private static final double OUTER_RED_TRENCH_MARK  = 13.0;
    private static final double INNER_RED_TRENCH_MARK  = 10.877;
    private static final double INNER_BLUE_TRENCH_MARK = 5.633;
    private static final double OUTER_BLUE_TRENCH_MARK = 3.55;

    private static final double BLOCKED_CENTER_Y_HEIGHT = 1.524; // 60 inches
    private static final double BLOCKED_TRIM_X          = 0.127; // 5 inches

    private static final double midlineY = FieldConstants.FIELD_WIDTH / 2.0;

    private static final double yMinCenter = midlineY - (BLOCKED_CENTER_Y_HEIGHT / 2.0);
    private static final double yMaxCenter = midlineY + (BLOCKED_CENTER_Y_HEIGHT / 2.0);

    private static final double FAR_TRIANGLE_SHIFT = 0.1524; // 6 inches
    private static final double TRENCH_Y_MIN = 1.275;
    private static final double TRENCH_Y_MAX = 6.79;

    // Delta offsets
    private static final LoggedTunableNumber deltaXFar = new LoggedTunableNumber("RobotZone/DeltaXFar", 3.0);
    private static final LoggedTunableNumber deltaYFar = new LoggedTunableNumber("RobotZone/DeltaYFar", 0.5);
    private static final LoggedTunableNumber deltaXClose = new LoggedTunableNumber("RobotZone/DeltaXClose", 1.5);
    private static final LoggedTunableNumber deltaYClose = new LoggedTunableNumber("RobotZone/DeltaYClose", 1.0);

    // -----------------------------------------------------------------------
    // POLYGONS
    // -----------------------------------------------------------------------

    public static FRCPolygon BLOCKED_TRIANGLE_CLOSE_RED;
    public static FRCPolygon BLOCKED_TRIANGLE_FAR_RED;
    public static FRCPolygon BLOCKED_TRIANGLE_CLOSE_BLUE;
    public static FRCPolygon BLOCKED_TRIANGLE_FAR_BLUE;

    static {
        updatePolygons();
    }

    private static void updatePolygons() {
        double dXF = deltaXFar.get();
        double dYF = deltaYFar.get();
        double dXC = deltaXClose.get();
        double dYC = deltaYClose.get();

        BLOCKED_TRIANGLE_CLOSE_RED = new FRCPolygon("BlockedTriangleCloseRed",
            new Translation2d(INNER_RED_TRENCH_MARK,               midlineY - dYC),
            new Translation2d(INNER_RED_TRENCH_MARK,               midlineY + dYC),
            new Translation2d(INNER_RED_TRENCH_MARK - dXC,  midlineY)
        );

        BLOCKED_TRIANGLE_FAR_RED = new FRCPolygon("BlockedTriangleFarRed",
            new Translation2d(OUTER_BLUE_TRENCH_MARK + FAR_TRIANGLE_SHIFT,            midlineY - dYF),
            new Translation2d(OUTER_BLUE_TRENCH_MARK + FAR_TRIANGLE_SHIFT,            midlineY + dYF),
            new Translation2d(OUTER_BLUE_TRENCH_MARK + FAR_TRIANGLE_SHIFT - dXF, midlineY)
        );

        BLOCKED_TRIANGLE_CLOSE_BLUE = new FRCPolygon("BlockedTriangleCloseBlue",
            new Translation2d(INNER_BLUE_TRENCH_MARK,              midlineY - dYC),
            new Translation2d(INNER_BLUE_TRENCH_MARK,              midlineY + dYC),
            new Translation2d(INNER_BLUE_TRENCH_MARK + dXC, midlineY)
        );

        BLOCKED_TRIANGLE_FAR_BLUE = new FRCPolygon("BlockedTriangleFarBlue",
            new Translation2d(OUTER_RED_TRENCH_MARK - FAR_TRIANGLE_SHIFT,             midlineY - dYF),
            new Translation2d(OUTER_RED_TRENCH_MARK - FAR_TRIANGLE_SHIFT,             midlineY + dYF),
            new Translation2d(OUTER_RED_TRENCH_MARK - FAR_TRIANGLE_SHIFT + dXF, midlineY)
        );
    }

    // -----------------------------------------------------------------------
    // BLOCKED & TRENCH ZONES (split vertical strips)
    // -----------------------------------------------------------------------
    public static final FRCPolygon TRENCH_ZONE = new FRCPolygon("TrenchZone",
        List.of(
            // Red Top
            new Translation2d[] {
                new Translation2d(INNER_RED_TRENCH_MARK, TRENCH_Y_MAX),
                new Translation2d(OUTER_RED_TRENCH_MARK, TRENCH_Y_MAX),
                new Translation2d(OUTER_RED_TRENCH_MARK, FieldConstants.FIELD_WIDTH),
                new Translation2d(INNER_RED_TRENCH_MARK, FieldConstants.FIELD_WIDTH)
            },
            // Red Bottom
            new Translation2d[] {
                new Translation2d(INNER_RED_TRENCH_MARK, 0),
                new Translation2d(OUTER_RED_TRENCH_MARK, 0),
                new Translation2d(OUTER_RED_TRENCH_MARK, TRENCH_Y_MIN),
                new Translation2d(INNER_RED_TRENCH_MARK, TRENCH_Y_MIN)
            },
            // Blue Top
            new Translation2d[] {
                new Translation2d(OUTER_BLUE_TRENCH_MARK, TRENCH_Y_MAX),
                new Translation2d(INNER_BLUE_TRENCH_MARK, TRENCH_Y_MAX),
                new Translation2d(INNER_BLUE_TRENCH_MARK, FieldConstants.FIELD_WIDTH),
                new Translation2d(OUTER_BLUE_TRENCH_MARK, FieldConstants.FIELD_WIDTH)
            },
            // Blue Bottom
            new Translation2d[] {
                new Translation2d(OUTER_BLUE_TRENCH_MARK, 0),
                new Translation2d(INNER_BLUE_TRENCH_MARK, 0),
                new Translation2d(INNER_BLUE_TRENCH_MARK, TRENCH_Y_MIN),
                new Translation2d(OUTER_BLUE_TRENCH_MARK, TRENCH_Y_MIN)
            }
        )
    );

    public static final FRCPolygon HUB_ZONE = new FRCPolygon("HubZone",
        List.of(
            // Red Center
            new Translation2d[] {
                new Translation2d(INNER_RED_TRENCH_MARK - FAR_TRIANGLE_SHIFT,               yMinCenter),
                new Translation2d(OUTER_RED_TRENCH_MARK - BLOCKED_TRIM_X, yMinCenter),
                new Translation2d(OUTER_RED_TRENCH_MARK - BLOCKED_TRIM_X, yMaxCenter),
                new Translation2d(INNER_RED_TRENCH_MARK - FAR_TRIANGLE_SHIFT,               yMaxCenter)
            },
            // Blue Center
            new Translation2d[] {
                new Translation2d(OUTER_BLUE_TRENCH_MARK + BLOCKED_TRIM_X, yMinCenter),
                new Translation2d(INNER_BLUE_TRENCH_MARK + FAR_TRIANGLE_SHIFT,               yMinCenter),
                new Translation2d(INNER_BLUE_TRENCH_MARK + FAR_TRIANGLE_SHIFT,               yMaxCenter),
                new Translation2d(OUTER_BLUE_TRENCH_MARK + BLOCKED_TRIM_X, yMaxCenter)
            }
        )
    );

    // -----------------------------------------------------------------------
    // ALLIANCE SIDE POLYGONS (for logging)
    // -----------------------------------------------------------------------
    public static final FRCPolygon ALLIANCE_RED = new FRCPolygon("AllianceRed",
        new Translation2d(FieldConstants.FIELD_LENGTH,                FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_RED_TRENCH_MARK,                      FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_RED_TRENCH_MARK,                      0),
        new Translation2d(FieldConstants.FIELD_LENGTH,                0)
    );

    public static final FRCPolygon ALLIANCE_BLUE = new FRCPolygon("AllianceBlue",
        new Translation2d(0,                               FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_BLUE_TRENCH_MARK,          FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_BLUE_TRENCH_MARK,          0),
        new Translation2d(0,                               0)
    );

    // -----------------------------------------------------------------------
    // ZONE LOOKUP
    // -----------------------------------------------------------------------
    public static Zones getZone() {
        return getZoneAt(RobotState.getDrive().getPose().getTranslation());
    }

    public static Zones getZoneAt(Pose2d pose) {
        return getZoneAt(pose.getTranslation());
    }

    public static Zones getZoneAt(Translation2d pose) {
        LoggedTunableNumber.ifChanged(
            RobotZone.class.hashCode(),
            RobotZone::updatePolygons,
            deltaXFar,
            deltaYFar,
            deltaXClose,
            deltaYClose);

        if (!DriverStation.getAlliance().isPresent()) {
            return Zones.DEPOT;
        }

        boolean isRed = DriverStation.getAlliance().get() == Alliance.Red;

        // 1. Hub rectangle strips (both sides of field)
        if (HUB_ZONE.contains(pose)) return Zones.HUB;

        // 2. Trench zones
        if (TRENCH_ZONE.contains(pose)) return Zones.TRENCH;

        // 3. Alliance Zone (X-coordinate check - overrides everything except Hub/Trench)
        if (isRed) {
            if (pose.getX() > OUTER_RED_TRENCH_MARK) return Zones.ALLIANCE;

            // Split the bump strip vertically; the half closer to alliance side counts as ALLIANCE
            double redBumpSplitX = (INNER_RED_TRENCH_MARK + OUTER_RED_TRENCH_MARK) / 2.0;
            if (pose.getY() >= TRENCH_Y_MIN && pose.getY() <= TRENCH_Y_MAX && pose.getX() >= redBumpSplitX) {
                return Zones.ALLIANCE;
            }
        } else {
            if (pose.getX() < OUTER_BLUE_TRENCH_MARK) return Zones.ALLIANCE;

            // Split the bump strip vertically; the half closer to alliance side counts as ALLIANCE
            double blueBumpSplitX = (INNER_BLUE_TRENCH_MARK + OUTER_BLUE_TRENCH_MARK) / 2.0;
            if (pose.getY() >= TRENCH_Y_MIN && pose.getY() <= TRENCH_Y_MAX && pose.getX() <= blueBumpSplitX) {
                return Zones.ALLIANCE;
            }
        }

        // 4. Blocked triangles
        if (isRed) {
            if (BLOCKED_TRIANGLE_FAR_RED.contains(pose))   return Zones.BLOCKED;
            if (BLOCKED_TRIANGLE_CLOSE_RED.contains(pose)) return Zones.BLOCKED;
        } else {
            if (BLOCKED_TRIANGLE_FAR_BLUE.contains(pose))   return Zones.BLOCKED;
            if (BLOCKED_TRIANGLE_CLOSE_BLUE.contains(pose)) return Zones.BLOCKED;
        }

        // 5. Depot vs Outpost (Binary field split for all other areas)
        if (isRed) {
            return (pose.getY() < midlineY) ? Zones.DEPOT : Zones.OUTPOST;
        } else {
            return (pose.getY() > midlineY) ? Zones.DEPOT : Zones.OUTPOST;
        }
    }

    public static Pose2d predictPose(
        Pose2d startPose,
        ChassisSpeeds robotRelativeSpeeds,
        double horizonSeconds) {
        return startPose.exp(
            new Twist2d(
                robotRelativeSpeeds.vxMetersPerSecond * horizonSeconds,
                robotRelativeSpeeds.vyMetersPerSecond * horizonSeconds,
            robotRelativeSpeeds.omegaRadiansPerSecond * horizonSeconds));
    }

    public static boolean willCrossTrenchWithin(
        Pose2d startPose,
        ChassisSpeeds robotRelativeSpeeds,
        double horizonSeconds) {
        Pose2d predictedPose = predictPose(startPose, robotRelativeSpeeds, horizonSeconds);
        return willCrossTrenchBetween(startPose, predictedPose);
    }

    public static boolean willCrossTrenchBetween(
        Pose2d startPose,
        Pose2d predictedPose) {
        LoggedTunableNumber.ifChanged(
            RobotZone.class.hashCode(),
            RobotZone::updatePolygons,
            deltaXFar,
            deltaYFar,
            deltaXClose,
            deltaYClose);

        Translation2d start = startPose.getTranslation();
        Translation2d end = predictedPose.getTranslation();
        return lineIntersectsPolygon(TRENCH_ZONE, start, end);
    }

    private static boolean lineIntersectsPolygon(
        FRCPolygon polygon,
        Translation2d start,
        Translation2d end) {
        if (polygon.contains(start) || polygon.contains(end)) {
            return true;
        }

        PathIterator iterator = polygon.getPath().getPathIterator(null);
        double[] coords = new double[6];
        double startX = start.getX();
        double startY = start.getY();
        double endX = end.getX();
        double endY = end.getY();

        double firstX = 0.0;
        double firstY = 0.0;
        double lastX = 0.0;
        double lastY = 0.0;
        boolean hasPoint = false;

        while (!iterator.isDone()) {
            int type = iterator.currentSegment(coords);
            if (type == PathIterator.SEG_MOVETO) {
                firstX = coords[0];
                firstY = coords[1];
                lastX = firstX;
                lastY = firstY;
                hasPoint = true;
            } else if (type == PathIterator.SEG_LINETO) {
                double x = coords[0];
                double y = coords[1];
                if (Line2D.linesIntersect(startX, startY, endX, endY, lastX, lastY, x, y)) {
                    return true;
                }
                lastX = x;
                lastY = y;
            } else if (type == PathIterator.SEG_CLOSE && hasPoint) {
                if (Line2D.linesIntersect(startX, startY, endX, endY, lastX, lastY, firstX, firstY)) {
                    return true;
                }
            }
            iterator.next();
        }

        return false;
    }

    public static void logZones() {
        LoggedTunableNumber.ifChanged(RobotZone.class.hashCode(), RobotZone::updatePolygons, deltaXFar, deltaYFar, deltaXClose, deltaYClose);
        boolean isRed = DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == Alliance.Red;

        if (isRed) {
            Logger.recordOutput("Zones/BlockedTriangleFar", BLOCKED_TRIANGLE_FAR_RED.getVertices());
            Logger.recordOutput("Zones/BlockedTriangleClose", BLOCKED_TRIANGLE_CLOSE_RED.getVertices());
            Logger.recordOutput("Zones/HubZone", HUB_ZONE.getVertices());
            Logger.recordOutput("Zones/TrenchZone", TRENCH_ZONE.getVertices());
            Logger.recordOutput("Zones/AllianceSide", ALLIANCE_RED.getVertices());
        } else {
            Logger.recordOutput("Zones/BlockedTriangleFar", BLOCKED_TRIANGLE_FAR_BLUE.getVertices());
            Logger.recordOutput("Zones/BlockedTriangleClose", BLOCKED_TRIANGLE_CLOSE_BLUE.getVertices());
            Logger.recordOutput("Zones/HubZone", HUB_ZONE.getVertices());
            Logger.recordOutput("Zones/TrenchZone", TRENCH_ZONE.getVertices());
            Logger.recordOutput("Zones/AllianceSide", ALLIANCE_BLUE.getVertices());
        }
    }
}
