package frc.robot.auto.pathgen;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.auto.GameObject;
import frc.robot.auto.WorldModel;
import frc.robot.auto.constraints.FieldZone;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import static frc.robot.Constants.FieldConstants.*;

public class TaskPlanner {

    private final WorldModel worldModel;
    private final Supplier<Pose2d> poseSupplier;
    private final PathConstraints pathConstraints;

    private Translation2d depotLocation = new Translation2d(2.0, 4.0);
    private Translation2d climbLocation = new Translation2d(8.27, 4.0);

    private final List<FieldZone> obstacles = new ArrayList<>();
    private final List<Translation2d> passages = new ArrayList<>();

    private static final double MAX_PICKUP_DEVIATION = 3.0;

    private static final double HUB_WIDTH = 1.0;
    private static final double HUB_HEIGHT = 1.5;

    public TaskPlanner(WorldModel worldModel, Supplier<Pose2d> poseSupplier) {
        this(worldModel, poseSupplier,
                new PathConstraints(4.0, 3.0, Units.degreesToRadians(540), Units.degreesToRadians(720)));
    }

    public TaskPlanner(WorldModel worldModel, Supplier<Pose2d> poseSupplier, PathConstraints pathConstraints) {
        this.worldModel = worldModel;
        this.poseSupplier = poseSupplier;
        this.pathConstraints = pathConstraints;

        initializeFieldLayout();
    }

    private void initializeFieldLayout() {
        obstacles.add(FieldZone.createRect("BlueHub", FieldZone.ZoneType.RESTRICTED,
                Blue.HUB_CENTER_X, Blue.HUB_CENTER_Y, HUB_WIDTH, HUB_HEIGHT));

        obstacles.add(FieldZone.createRect("RedHub", FieldZone.ZoneType.RESTRICTED,
                Red.HUB_CENTER_X, Red.HUB_CENTER_Y, HUB_WIDTH, HUB_HEIGHT));

        passages.add(new Translation2d(Blue.TRENCH_RIGHT_RIGHT_X, Blue.TRENCH_RIGHT_RIGHT_Y));
        passages.add(new Translation2d(Blue.TRENCH_LEFT_4_X, Blue.TRENCH_LEFT_4_Y));
        passages.add(new Translation2d(Blue.CLIMB_CENTER_X + 2.0, Blue.CLIMB_CENTER_Y));

        passages.add(new Translation2d(Red.TRENCH_LEFT_LEFT_X, Red.TRENCH_LEFT_LEFT_Y));
        passages.add(new Translation2d(Red.TRENCH_RIGHT_LEFT_X, Red.TRENCH_RIGHT_LEFT_Y));
        passages.add(new Translation2d(Red.CLIMB_CENTER_X - 2.0, Red.CLIMB_CENTER_Y));

        Logger.recordOutput("TaskPlanner/Obstacles", obstacles.size());
        Logger.recordOutput("TaskPlanner/Passages", passages.size());
    }

    public TaskPlanner addObstacle(FieldZone obstacle) {
        obstacles.add(obstacle);
        Logger.recordOutput("TaskPlanner/Obstacles", obstacles.size());
        return this;
    }

    public TaskPlanner clearObstacles() {
        obstacles.clear();
        return this;
    }

    public void setDepotLocation(Translation2d location) {
        this.depotLocation = location;
    }

    public void setScoringLocation(Translation2d location) {
        /* Not used currently */ }

    public void setClimbLocation(Translation2d location) {
        this.climbLocation = location;
    }

    public boolean isBlocked(Translation2d position) {
        for (FieldZone obstacle : obstacles) {
            if (obstacle.containsPoint(position)) {
                Logger.recordOutput("TaskPlanner/BlockedByObstacle", obstacle.getName());
                return true;
            }
        }
        return false;
    }

    private boolean pathCrossesObstacle(Translation2d from, Translation2d to) {
        int samples = 20;
        for (int i = 1; i < samples; i++) {
            double t = (double) i / samples;
            Translation2d point = from.interpolate(to, t);
            if (isBlocked(point)) {
                return true;
            }
        }
        return false;
    }

    public Command driveToCommand(Pose2d target) {
        if (!AutoBuilder.isConfigured()) {
            return Commands.print("ERROR: PathPlanner not configured!");
        }
        if (isBlocked(target.getTranslation())) {
            Logger.recordOutput("TaskPlanner/Error", "Target inside obstacle: " + target);
            return Commands.print("Target blocked!");
        }

        return Commands.defer(() -> {
            Translation2d currentPos = poseSupplier.get().getTranslation();
            Translation2d targetPos = target.getTranslation();

            if (pathCrossesObstacle(currentPos, targetPos)) {
                Logger.recordOutput("TaskPlanner/Routing", "Via passage");
                return routeViaPassage(currentPos, target);
            } else {
                Logger.recordOutput("TaskPlanner/Routing", "Direct");
                return AutoBuilder.pathfindToPose(target, pathConstraints, 0.0);
            }
        }, java.util.Set.of());
    }

    private Command routeViaPassage(Translation2d from, Pose2d target) {
        Translation2d bestPassage = findBestPassage(from, target.getTranslation());

        if (bestPassage == null) {
            Logger.recordOutput("TaskPlanner/Warning", "No valid passage found, trying direct");
            return AutoBuilder.pathfindToPose(target, pathConstraints, 0.0);
        }

        Logger.recordOutput("TaskPlanner/Waypoint", bestPassage);

        Rotation2d waypointHeading = new Rotation2d(
                target.getTranslation().getX() - bestPassage.getX(),
                target.getTranslation().getY() - bestPassage.getY());
        Pose2d waypointPose = new Pose2d(bestPassage, waypointHeading);

        return Commands.sequence(
                AutoBuilder.pathfindToPose(waypointPose, pathConstraints, 1.0)
                        .until(() -> isAtPose(waypointPose, 0.5)),
                AutoBuilder.pathfindToPose(target, pathConstraints, 0.0));
    }

    private Translation2d findBestPassage(Translation2d from, Translation2d to) {
        Translation2d best = null;
        double bestScore = Double.MAX_VALUE;

        for (Translation2d passage : passages) {
            if (isBlocked(passage))
                continue;
            // Check if getting TO the passage is blocked
            if (pathCrossesObstacle(from, passage))
                continue;
            // Check if getting FROM passage to target is blocked
            if (pathCrossesObstacle(passage, to))
                continue;

            double totalDist = from.getDistance(passage) + passage.getDistance(to);

            // Prefer passages on same side (top/bottom)
            boolean sameSide = (from.getY() < FIELD_WIDTH / 2) == (passage.getY() < FIELD_WIDTH / 2);
            double sideBonus = sameSide ? 0.0 : 1.0;

            double score = totalDist + sideBonus;

            if (score < bestScore) {
                bestScore = score;
                best = passage;
            }
        }
        return best;
    }

    public Command driveWithOpportunisticPickup(Pose2d destination) {
        return Commands.sequence(
                Commands.runOnce(() -> Logger.recordOutput("TaskPlanner/Mode", "OpportunisticPickup")),
                Commands.repeatingSequence(
                        Commands.either(
                                // Fuel detected - grab it
                                Commands.sequence(
                                        Commands.runOnce(
                                                () -> Logger.recordOutput("TaskPlanner/Status", "Deviating for fuel")),
                                        Commands.defer(() -> {
                                            Optional<GameObject> fuel = findOpportunisticFuel(destination);
                                            if (fuel.isPresent()) {
                                                return driveToCommand(new Pose2d(fuel.get().position(),
                                                        getHeadingTo(fuel.get().position())));
                                            }
                                            return Commands.none();
                                        }, java.util.Set.of()),
                                        Commands.waitSeconds(0.3)),
                                Commands.sequence(
                                        Commands.runOnce(() -> Logger.recordOutput("TaskPlanner/Status",
                                                "Driving to destination")),
                                        driveToCommand(destination).withTimeout(5.0)),
                                () -> findOpportunisticFuel(destination).isPresent()))
                        .until(() -> isAtPose(destination, 0.3))
                        .withTimeout(30.0))
                .withName("OpportunisticPickup");
    }

    private Optional<GameObject> findOpportunisticFuel(Pose2d destination) {
        List<GameObject> allFuel = worldModel.getDetectedObjectsByType(GameObject.ObjectType.FUEL);
        Translation2d robotPos = poseSupplier.get().getTranslation();
        Translation2d destPos = destination.getTranslation();

        // Time Management
        double timeRemaining = edu.wpi.first.wpilibj.DriverStation.getMatchTime();
        // If in simulation or teleop where match time might be -1, assume plenty of
        // time
        if (timeRemaining < 0)
            timeRemaining = 15.0;

        // Reserve 2.5s for climbing + buffer
        double timeToReturn = 2.5;
        if (timeRemaining < timeToReturn) {
            Logger.recordOutput("TaskPlanner/Logic", "Low Time: " + timeRemaining);
            return Optional.empty();
        }

        GameObject bestFuel = null;
        double maxScore = -Double.MAX_VALUE;

        for (GameObject fuel : allFuel) {
            Translation2d fuelPos = fuel.position();
            double distToFuel = robotPos.getDistance(fuelPos);

            // Calculate detour cost: (Robot->Fuel + Fuel->Dest) - (Robot->Dest)
            double distFuelToDest = fuelPos.getDistance(destPos); // Additional path
            double directDist = robotPos.getDistance(destPos);
            double detourCost = (distToFuel + distFuelToDest) - directDist;

            // Estimated time for this detour (Drive speed approx 3 m/s)
            double extraTimeForDetour = (detourCost / 3.0) + 0.5; // +0.5s for intake alignment

            if (timeRemaining - extraTimeForDetour < timeToReturn) {
                // Not enough time for this specific fuel
                continue;
            }

            // Basic validity checks
            if (distToFuel > MAX_PICKUP_DEVIATION ||
                    worldModel.hasGamePiece() ||
                    isBlocked(fuelPos)) {
                continue;
            }

            // Weighted Scoring:
            // 1. Detour Score: Lower detour is better.
            double detourScore = -detourCost * 2.0;

            // 2. Distance Score: Closer fuel is better (linear decay)
            double distanceScore = -distToFuel * 1.0;

            // 3. Density Score: Count neighbors within small radius (e.g. 0.75m)
            int neighbors = 0;
            for (GameObject other : allFuel) {
                if (other != fuel && other.position().getDistance(fuelPos) < 0.75) {
                    neighbors++;
                }
            }
            double densityScore = neighbors * 1.5; // High value for clusters

            double totalScore = detourScore + distanceScore + densityScore;

            if (totalScore > maxScore) {
                maxScore = totalScore;
                bestFuel = fuel;
            }
        }

        if (bestFuel != null) {
            Logger.recordOutput("TaskPlanner/Logic", "Targeting Fuel at " + bestFuel.position());
        }

        return Optional.ofNullable(bestFuel);
    }

    public Command dynamicScoreAndClimb() {
        return Commands.sequence(
                Commands.print("[DynamicAuto] Starting..."),
                Commands.print("[DynamicAuto] Scoring preload..."),
                Commands.waitSeconds(0.3),
                Commands.print("[DynamicAuto] Driving to depot..."),
                driveWithOpportunisticPickup(new Pose2d(depotLocation, getHeadingTo(depotLocation))),
                Commands.print("[DynamicAuto] Driving to climb..."),
                driveWithOpportunisticPickup(new Pose2d(climbLocation, new Rotation2d())),
                Commands.print("[DynamicAuto] Climbing...")).withName("Dynamic Score+Climb");
    }

    public Command fullFieldAuto() {
        return Commands.sequence(
                Commands.print("[FullField] Testing full field"),
                driveWithOpportunisticPickup(new Pose2d(
                        Red.DEPOT_X,
                        Red.DEPOT_Y,
                        Rotation2d.fromDegrees(180))),
                driveWithOpportunisticPickup(new Pose2d(
                        Blue.DEPOT_X,
                        Blue.DEPOT_Y,
                        new Rotation2d())))
                .withName("Full Field Auto");
    }

    private Rotation2d getHeadingTo(Translation2d target) {
        Translation2d current = poseSupplier.get().getTranslation();
        Translation2d toTarget = target.minus(current);
        if (toTarget.getNorm() < 0.01)
            return poseSupplier.get().getRotation();
        return new Rotation2d(toTarget.getX(), toTarget.getY());
    }

    private boolean isAtPose(Pose2d target, double toleranceMeters) {
        return poseSupplier.get().getTranslation().getDistance(target.getTranslation()) < toleranceMeters;
    }

    public PathConstraints getPathConstraints() {
        return pathConstraints;
    }
}
