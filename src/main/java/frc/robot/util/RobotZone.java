package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.FieldConstants;
import frc.robot.RobotState;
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
        LoggedTunableNumber.ifChanged(RobotZone.class.hashCode(), RobotZone::updatePolygons, deltaXFar, deltaYFar, deltaXClose, deltaYClose);
        Translation2d pose = (RobotBase.isSimulation() || RobotState.getLocalization().getQuestNavIO() == null || RobotState.getLocalization().getQuestNavIO().isQuestInvalid() || !RobotState.getLocalization().getQuestNavIO().isConnected())? RobotState.getDrive().getPose().getTranslation() : RobotState.getLocalization().getQuestNavIO().getRobotPose().getTranslation();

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
