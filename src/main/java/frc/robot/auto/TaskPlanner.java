package frc.robot.auto;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.util.FieldZone;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import static frc.robot.FieldConstants.*;

public class TaskPlanner {

    private final Supplier<List<GameObject>> detectionSupplier;
    private final Supplier<Pose2d> poseSupplier;
    private final PathConstraints pathConstraints;

    private Translation2d depotLocation = new Translation2d(2.0, 4.0);
    private Translation2d climbLocation = new Translation2d(8.27, 4.0);

    private final List<FieldZone> obstacles = new ArrayList<>();
    private final List<Translation2d> passages = new ArrayList<>();

    private static final double MAX_PICKUP_DEVIATION = 3.0;

    private static final double HUB_WIDTH = 1.0;
    private static final double HUB_HEIGHT = 1.5;

    public TaskPlanner(Supplier<List<GameObject>> detectionSupplier, Supplier<Pose2d> poseSupplier) {
        this(detectionSupplier, poseSupplier,
                new PathConstraints(4.0, 3.0, Units.degreesToRadians(540), Units.degreesToRadians(720)));
    }

    public TaskPlanner(Supplier<List<GameObject>> detectionSupplier, Supplier<Pose2d> poseSupplier,
            PathConstraints pathConstraints) {
        this.detectionSupplier = detectionSupplier;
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
    }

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
            if (pathCrossesObstacle(from, passage))
                continue;
            if (pathCrossesObstacle(passage, to))
                continue;

            double totalDist = from.getDistance(passage) + passage.getDistance(to);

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
        List<GameObject> allFuel = detectionSupplier.get();
        Translation2d robotPosition = poseSupplier.get().getTranslation();
        Translation2d destinationPosition = destination.getTranslation();

        double timeRemaining = edu.wpi.first.wpilibj.DriverStation.getMatchTime();
        if (timeRemaining < 0)
            timeRemaining = 15.0;

        double timeToReturn = 2.5;
        if (timeRemaining < timeToReturn) {
            Logger.recordOutput("TaskPlanner/Logic", "Low Time: " + timeRemaining);
            return Optional.empty();
        }

        GameObject bestFuel = null;
        double maxScore = -Double.MAX_VALUE;

        for (GameObject fuel : allFuel) {
            Translation2d fuelPosition = fuel.position();
            double distanceToFuel = robotPosition.getDistance(fuelPosition);

            double distanceFuelToDestination = fuelPosition.getDistance(destinationPosition);
            double directDistance = robotPosition.getDistance(destinationPosition);
            double detourCost = (distanceToFuel + distanceFuelToDestination) - directDistance;

            double extraTimeForDetour = (detourCost / 3.0) + 0.5;

            if (timeRemaining - extraTimeForDetour < timeToReturn) {
                continue;
            }

            if (distanceToFuel > MAX_PICKUP_DEVIATION ||
                    isBlocked(fuelPosition)) {
                continue;
            }

            double detourScore = -detourCost * 2.0;

            double distanceScore = -distanceToFuel * 1.0;

            int neighbors = 0;
            for (GameObject other : allFuel) {
                if (other != fuel && other.position().getDistance(fuelPosition) < 0.75) {
                    neighbors++;
                }
            }
            double densityScore = neighbors * 1.5;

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
