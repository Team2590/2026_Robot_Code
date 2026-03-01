package frc.robot.util;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.FieldConstants;
import frc.robot.RobotState;
import java.util.List;
import org.littletonrobotics.junction.Logger;

public class RobotZone {
    public static enum Zones {
        SHOOTING,
        NEUTRAL,
        OPPOSING,
        BLOCKED
    }

    public static enum FieldSide {
        DEPOT_SIDE,
        OUTPOST_SIDE,
        UNKNOWN
    }

    // Trench X marks
    private static final double OUTER_RED_TRENCH_MARK  = 13.0;
    private static final double INNER_RED_TRENCH_MARK  = 10.877;
    private static final double INNER_BLUE_TRENCH_MARK = 5.633;
    private static final double OUTER_BLUE_TRENCH_MARK = 3.55;

    // Delta offsets
    private static final double deltaXFar   = 1.0;  // δfar  - wider notch at trench mouth
    private static final double deltaYFar   = 1.0;
    private static final double deltaXClose = 0.5;  // δclose - tighter notch near hub
    private static final double deltaYClose = 0.5;

    private static final double midlineY = FieldConstants.FIELD_WIDTH / 2.0;

    // -----------------------------------------------------------------------
    // BLOCKED TRIANGLES
    // -----------------------------------------------------------------------

    public static final FRCPolygon BLOCKED_TRIANGLE_CLOSE_RED = new FRCPolygon("BlockedTriangleCloseRed",
        new Translation2d(INNER_RED_TRENCH_MARK,               midlineY - deltaYClose),
        new Translation2d(INNER_RED_TRENCH_MARK,               midlineY + deltaYClose),
        new Translation2d(INNER_RED_TRENCH_MARK - deltaXClose,  midlineY)
    );

    public static final FRCPolygon BLOCKED_TRIANGLE_FAR_RED = new FRCPolygon("BlockedTriangleFarRed",
        new Translation2d(OUTER_BLUE_TRENCH_MARK,            midlineY - deltaYFar),
        new Translation2d(OUTER_BLUE_TRENCH_MARK,            midlineY + deltaYFar),
        new Translation2d(OUTER_BLUE_TRENCH_MARK - deltaXFar, midlineY)
    );

    public static final FRCPolygon BLOCKED_TRIANGLE_CLOSE_BLUE = new FRCPolygon("BlockedTriangleCloseBlue",
        new Translation2d(INNER_BLUE_TRENCH_MARK,              midlineY - deltaYClose),
        new Translation2d(INNER_BLUE_TRENCH_MARK,              midlineY + deltaYClose),
        new Translation2d(INNER_BLUE_TRENCH_MARK + deltaXClose, midlineY)
    );

    public static final FRCPolygon BLOCKED_TRIANGLE_FAR_BLUE = new FRCPolygon("BlockedTriangleFarBlue",
        new Translation2d(OUTER_RED_TRENCH_MARK,             midlineY - deltaYFar),
        new Translation2d(OUTER_RED_TRENCH_MARK,             midlineY + deltaYFar),
        new Translation2d(OUTER_RED_TRENCH_MARK + deltaXFar, midlineY)
    );

    // -----------------------------------------------------------------------
    // BLOCKED ZONES (full-width vertical strips covering both trench areas)
    // -----------------------------------------------------------------------
    public static final FRCPolygon BLOCKED_ZONE = new FRCPolygon("BlockedZone",
        List.of(
            new Translation2d[] {
                new Translation2d(INNER_RED_TRENCH_MARK,  0),
                new Translation2d(OUTER_RED_TRENCH_MARK,  0),
                new Translation2d(OUTER_RED_TRENCH_MARK,  FieldConstants.FIELD_WIDTH),
                new Translation2d(INNER_RED_TRENCH_MARK,  FieldConstants.FIELD_WIDTH)
            },
            new Translation2d[] {
                new Translation2d(OUTER_BLUE_TRENCH_MARK, 0),
                new Translation2d(INNER_BLUE_TRENCH_MARK, 0),
                new Translation2d(INNER_BLUE_TRENCH_MARK, FieldConstants.FIELD_WIDTH),
                new Translation2d(OUTER_BLUE_TRENCH_MARK, FieldConstants.FIELD_WIDTH)
            }
        )
    );

    // -----------------------------------------------------------------------
    // OPPOSING ZONE (enemy alliance area)
    // -----------------------------------------------------------------------
    public static final FRCPolygon OPPOSING_ZONE_RED = new FRCPolygon("OpposingZoneRed",
        new Translation2d(0,                               FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_BLUE_TRENCH_MARK,          FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_BLUE_TRENCH_MARK,          midlineY + deltaYFar),
        new Translation2d(OUTER_BLUE_TRENCH_MARK - deltaXFar, midlineY),
        new Translation2d(OUTER_BLUE_TRENCH_MARK,          midlineY - deltaYFar),
        new Translation2d(OUTER_BLUE_TRENCH_MARK,          0),
        new Translation2d(0,                               0)
    );

    public static final FRCPolygon OPPOSING_ZONE_BLUE = new FRCPolygon("OpposingZoneBlue",
        new Translation2d(FieldConstants.FIELD_LENGTH,                FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_RED_TRENCH_MARK,                      FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_RED_TRENCH_MARK,                      midlineY + deltaYFar),
        new Translation2d(OUTER_RED_TRENCH_MARK + deltaXFar,          midlineY),
        new Translation2d(OUTER_RED_TRENCH_MARK,                      midlineY - deltaYFar),
        new Translation2d(OUTER_RED_TRENCH_MARK,                      0),
        new Translation2d(FieldConstants.FIELD_LENGTH,                0)
    );

    // -----------------------------------------------------------------------
    // SHOOTING AREA (own scoring area — simple rectangle)
    // -----------------------------------------------------------------------
    public static final FRCPolygon SHOOTING_AREA_RED = new FRCPolygon("ShootingAreaRed",
        new Translation2d(FieldConstants.FIELD_LENGTH,                FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_RED_TRENCH_MARK,                      FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_RED_TRENCH_MARK,                      0),
        new Translation2d(FieldConstants.FIELD_LENGTH,                0)
    );

    public static final FRCPolygon SHOOTING_AREA_BLUE = new FRCPolygon("ShootingAreaBlue",
        new Translation2d(0,                               FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_BLUE_TRENCH_MARK,          FieldConstants.FIELD_WIDTH),
        new Translation2d(OUTER_BLUE_TRENCH_MARK,          0),
        new Translation2d(0,                               0)
    );

    // -----------------------------------------------------------------------
    // ZONE LOOKUP
    // -----------------------------------------------------------------------
    public static Zones getZone() {
        Translation2d pose = RobotState.getDrive().getPose().getTranslation();

        if (!DriverStation.getAlliance().isPresent()) {
            return Zones.NEUTRAL;
        }

        boolean isRed = DriverStation.getAlliance().get() == Alliance.Red;

        // 1. Blocked triangles
        if (isRed) {
            if (BLOCKED_TRIANGLE_FAR_RED.contains(pose))   return Zones.BLOCKED;
            if (BLOCKED_TRIANGLE_CLOSE_RED.contains(pose)) return Zones.BLOCKED;
        } else {
            if (BLOCKED_TRIANGLE_FAR_BLUE.contains(pose))   return Zones.BLOCKED;
            if (BLOCKED_TRIANGLE_CLOSE_BLUE.contains(pose)) return Zones.BLOCKED;
        }

        // 2. Blocked rectangle strips (both sides of field)
        if (BLOCKED_ZONE.contains(pose)) return Zones.BLOCKED;

        // 3. Opposing (enemy alliance area)
        if (isRed  && OPPOSING_ZONE_RED.contains(pose))  return Zones.OPPOSING;
        if (!isRed && OPPOSING_ZONE_BLUE.contains(pose)) return Zones.OPPOSING;

        // 4. Shooting Area
        if (isRed  && SHOOTING_AREA_RED.contains(pose))  return Zones.SHOOTING;
        if (!isRed && SHOOTING_AREA_BLUE.contains(pose)) return Zones.SHOOTING;

        // 5. Neutral (middle of field — everything else)
        return Zones.NEUTRAL;
    }

    public static FieldSide getFieldSide() {
        Translation2d pose = RobotState.getDrive().getPose().getTranslation();
        if (pose.getY() < midlineY) {
            return FieldSide.DEPOT_SIDE;
        } else {
            return FieldSide.OUTPOST_SIDE;
        }
    }

    public static void logZones() {
        boolean isRed = DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == Alliance.Red;

        if (isRed) {
            Logger.recordOutput("Zones/BlockedTriangleFar", BLOCKED_TRIANGLE_FAR_RED.getVertices());
            Logger.recordOutput("Zones/BlockedTriangleClose", BLOCKED_TRIANGLE_CLOSE_RED.getVertices());
            Logger.recordOutput("Zones/BlockedZone", BLOCKED_ZONE.getVertices());
            Logger.recordOutput("Zones/OpposingZone", OPPOSING_ZONE_RED.getVertices());
            Logger.recordOutput("Zones/ShootingArea", SHOOTING_AREA_RED.getVertices());
        } else {
            Logger.recordOutput("Zones/BlockedTriangleFar", BLOCKED_TRIANGLE_FAR_BLUE.getVertices());
            Logger.recordOutput("Zones/BlockedTriangleClose", BLOCKED_TRIANGLE_CLOSE_BLUE.getVertices());
            Logger.recordOutput("Zones/BlockedZone", BLOCKED_ZONE.getVertices());
            Logger.recordOutput("Zones/OpposingZone", OPPOSING_ZONE_BLUE.getVertices());
            Logger.recordOutput("Zones/ShootingArea", SHOOTING_AREA_BLUE.getVertices());
        }
    }
}