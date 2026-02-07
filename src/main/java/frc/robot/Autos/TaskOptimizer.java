package frc.robot.Autos;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;

public class TaskOptimizer {

    public record FuelTarget(
            String name,
            Pose2d pose,
            int estimatedBalls,
            boolean isHumanPlayer,
            double priority) {

        public static FuelTarget fieldTarget(String name, Pose2d pose, int balls) {
            return new FuelTarget(name, pose, balls, false, 1.0);
        }

        public static FuelTarget humanPlayerTarget(String name, Pose2d pose) {
            return new FuelTarget(name, pose, 8, true, 0.8);
        }
    }

    public record TaskScore(
            FuelTarget target,
            double travelTime,
            double utility,
            boolean feasible) {

        public static TaskScore infeasible(FuelTarget target) {
            return new TaskScore(target, Double.MAX_VALUE, 0.0, false);
        }
    }

    private static final double POINTS_PER_BALL = 2.0;

    private static final double AVERAGE_VELOCITY = 2.5;

    private static final double PLANNING_OVERHEAD = 0.5;

    private static final double CLIMB_RETURN_TIME = 4.0;

    private static final double CLIMB_BUFFER = 2.0;

    private static final List<FuelTarget> FUEL_TARGETS = new ArrayList<>();

    private static java.util.function.Supplier<List<FuelTarget>> objectDetectionSupplier = ArrayList::new;

    static {
        initializeFuelTargets();
    }

    public static void setObjectDetectionSupplier(java.util.function.Supplier<List<FuelTarget>> supplier) {
        objectDetectionSupplier = supplier;
        Logger.recordOutput("TaskOptimizer/ObjectDetection", "Supplier configured");
    }

    private static void initializeFuelTargets() {
        double fieldCenterX = AutoConfig.FIELD_LENGTH / 2.0;

        FUEL_TARGETS.add(FuelTarget.fieldTarget(
                "NeutralLeft",
                new Pose2d(fieldCenterX, 6.5, Rotation2d.fromDegrees(90)),
                4));

        FUEL_TARGETS.add(FuelTarget.fieldTarget(
                "NeutralCenter",
                new Pose2d(fieldCenterX, 4.0, Rotation2d.fromDegrees(0)),
                5));

        FUEL_TARGETS.add(FuelTarget.fieldTarget(
                "NeutralRight",
                new Pose2d(fieldCenterX, 1.5, Rotation2d.fromDegrees(-90)),
                4));

        FUEL_TARGETS.add(FuelTarget.fieldTarget(
                "NeutralCenterLeft",
                new Pose2d(fieldCenterX - 1.0, 5.0, Rotation2d.fromDegrees(45)),
                3));

        FUEL_TARGETS.add(FuelTarget.fieldTarget(
                "NeutralCenterRight",
                new Pose2d(fieldCenterX - 1.0, 3.0, Rotation2d.fromDegrees(-45)),
                3));

        FUEL_TARGETS.add(FuelTarget.humanPlayerTarget(
                "BlueDepot",
                new Pose2d(frc.robot.FieldConstants.Blue.DEPOT_X + 0.8,
                        frc.robot.FieldConstants.Blue.DEPOT_Y,
                        Rotation2d.fromDegrees(-90))));

        FUEL_TARGETS.add(FuelTarget.humanPlayerTarget(
                "RedDepot",
                new Pose2d(frc.robot.FieldConstants.Red.DEPOT_X - 0.8,
                        frc.robot.FieldConstants.Red.DEPOT_Y,
                        Rotation2d.fromDegrees(90))));
    }

    public static Optional<FuelTarget> getOptimalTarget(
            Pose2d currentPose,
            int currentBallCount,
            double timeRemaining,
            NemesisAutoBuilder.Strategy strategy) {

        List<TaskScore> scores = new ArrayList<>();

        for (FuelTarget target : FUEL_TARGETS) {
            TaskScore score = evaluateTarget(target, currentPose, timeRemaining, strategy);
            scores.add(score);

            Logger.recordOutput("TaskOptimizer/Targets/" + target.name() + "/Utility", score.utility());
            Logger.recordOutput("TaskOptimizer/Targets/" + target.name() + "/TravelTime", score.travelTime());
            Logger.recordOutput("TaskOptimizer/Targets/" + target.name() + "/Feasible", score.feasible());
        }

        Optional<TaskScore> best = scores.stream()
                .filter(TaskScore::feasible)
                .max(Comparator.comparingDouble(TaskScore::utility));

        if (best.isPresent()) {
            Logger.recordOutput("TaskOptimizer/SelectedTarget", best.get().target().name());
            Logger.recordOutput("TaskOptimizer/SelectedUtility", best.get().utility());
            return Optional.of(best.get().target());
        }

        Logger.recordOutput("TaskOptimizer/SelectedTarget", "NONE");
        return Optional.empty();
    }

    private static TaskScore evaluateTarget(
            FuelTarget target,
            Pose2d currentPose,
            double timeRemaining,
            NemesisAutoBuilder.Strategy strategy) {

        Pose2d targetPose = maybeFlipForAlliance(target.pose());

        double travelTime = estimateTravelTime(currentPose, targetPose);

        double totalTimeNeeded = travelTime + estimateReturnToClimb(targetPose) + CLIMB_BUFFER;

        if (totalTimeNeeded > timeRemaining) {
            return TaskScore.infeasible(target);
        }

        double utility = target.estimatedBalls() * POINTS_PER_BALL / travelTime;

        if (strategy == NemesisAutoBuilder.Strategy.PASS && !target.isHumanPlayer()) {
            utility *= 0.7;
        }

        if (timeRemaining < 10.0) {
            utility *= (1.0 + (1.0 / travelTime) * 0.2);
        }

        return new TaskScore(target, travelTime, utility, true);
    }

    public static double estimateTravelTime(Pose2d from, Pose2d to) {
        double distance = from.getTranslation().getDistance(to.getTranslation());

        double baseTime = distance / AVERAGE_VELOCITY;

        double totalTime = baseTime + PLANNING_OVERHEAD;

        if (distance > 5.0) {
            totalTime += 0.5;
        }

        return totalTime;
    }

    private static double estimateReturnToClimb(Pose2d from) {
        Pose2d climbPose = PathManager.BLUE_CLIMB;
        if (PathManager.isRedAlliance()) {
            climbPose = new Pose2d(
                    AutoConfig.FIELD_LENGTH - climbPose.getX(),
                    climbPose.getY(),
                    climbPose.getRotation());
        }
        return estimateTravelTime(from, climbPose);
    }

    private static Pose2d maybeFlipForAlliance(Pose2d pose) {
        if (PathManager.isRedAlliance()) {
            return new Pose2d(
                    AutoConfig.FIELD_LENGTH - pose.getX(),
                    pose.getY(),
                    new Rotation2d(Math.PI - pose.getRotation().getRadians()));
        }
        return pose;
    }

    public static List<FuelTarget> getAllTargets() {
        List<FuelTarget> allTargets = new ArrayList<>(FUEL_TARGETS);

        try {
            List<FuelTarget> detected = objectDetectionSupplier.get();
            if (detected != null && !detected.isEmpty()) {
                allTargets.addAll(detected);
                Logger.recordOutput("TaskOptimizer/DetectedTargets", detected.size());
            }
        } catch (Exception e) {
            Logger.recordOutput("TaskOptimizer/DetectionError", e.getMessage());
        }

        return allTargets;
    }

    public static boolean hasTimeForCycle(Pose2d currentPose, double timeRemaining) {
        double minCycleTime = 6.0 + CLIMB_RETURN_TIME + CLIMB_BUFFER;
        return timeRemaining > minCycleTime;
    }

    public static Optional<FuelTarget> getNearestTarget(Pose2d currentPose) {
        return FUEL_TARGETS.stream()
                .min(Comparator.comparingDouble(
                        target -> estimateTravelTime(currentPose, maybeFlipForAlliance(target.pose()))));
    }
}
