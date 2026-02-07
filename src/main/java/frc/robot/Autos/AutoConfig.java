package frc.robot.Autos;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Filesystem;
import org.littletonrobotics.junction.Logger;

import java.io.File;
import java.io.IOException;
import java.util.*;

/**
 * Configuration and path registry for the autonomous system.
 * 
 * <p>
 * Loads all Choreo paths at robot startup and provides lookup by name
 * or by nearest starting pose. Contains timing constants for the autonomous
 * period.
 * 
 * <p>
 * This implementation loads trajectory data directly from Choreo .traj JSON
 * files
 * without requiring the ChoreoLib vendor dependency.
 * 
 * <p>
 * <b>Usage:</b> Call {@link #loadAllPaths()} once during robot initialization,
 * then use {@link #getPath(String)} or {@link #findNearestPath(Pose2d, Pose2d)}
 * during autonomous.
 */
public final class AutoConfig {

    public static final double AUTO_DURATION_SECONDS = 20.0;

    public static final double CLIMB_TRANSITION_TIME = 3.5;

    public static final double CLIMB_SAFETY_MARGIN = 0.5;
    public static final double SAFETY_MARGIN_SECONDS = 1.0;

    public static final double MIN_TIME_FOR_DYNAMIC_PATH = 2.0;

    /** Map of path names to loaded trajectories. */
    private static final Map<String, ChoreoTrajectory> pathRegistry = new HashMap<>();

    /** Flag indicating if paths have been loaded. */
    private static boolean pathsLoaded = false;

    /** Field length in meters. */
    public static final double FIELD_LENGTH = 16.54;

    /** Field width in meters. */
    public static final double FIELD_WIDTH = 8.21;

    /** Maximum distance (meters) to consider a path's start pose as "reachable". */
    public static final double MAX_PATH_START_DISTANCE = 0.5;

    private AutoConfig() {
        // Prevent instantiation
    }

    /**
     * Represents a single sample point along a trajectory.
     */
    public static class TrajectorySample {
        public final double timestamp;
        public final double x;
        public final double y;
        public final double heading;
        public final double vx;
        public final double vy;
        public final double omega;

        public TrajectorySample(double timestamp, double x, double y, double heading,
                double vx, double vy, double omega) {
            this.timestamp = timestamp;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.vx = vx;
            this.vy = vy;
            this.omega = omega;
        }

        public Pose2d getPose() {
            return new Pose2d(x, y, new Rotation2d(heading));
        }

        /**
         * Returns a mirrored sample for red alliance.
         */
        public TrajectorySample mirror() {
            return new TrajectorySample(
                    timestamp,
                    FIELD_LENGTH - x,
                    y,
                    Math.PI - heading,
                    -vx,
                    vy,
                    -omega);
        }
    }

    /**
     * Represents a complete Choreo trajectory.
     */
    public static class ChoreoTrajectory {
        private final String name;
        private final List<TrajectorySample> samples;
        private final double totalTime;

        public ChoreoTrajectory(String name, List<TrajectorySample> samples) {
            this.name = name;
            this.samples = samples;
            this.totalTime = samples.isEmpty() ? 0 : samples.get(samples.size() - 1).timestamp;
        }

        public String getName() {
            return name;
        }

        public double getTotalTime() {
            return totalTime;
        }

        public List<TrajectorySample> getSamples() {
            return samples;
        }

        public Optional<TrajectorySample> getInitialSample() {
            return samples.isEmpty() ? Optional.empty() : Optional.of(samples.get(0));
        }

        public Optional<TrajectorySample> getFinalSample() {
            return samples.isEmpty() ? Optional.empty() : Optional.of(samples.get(samples.size() - 1));
        }

        /**
         * Gets an interpolated sample at the specified time.
         */
        public Optional<TrajectorySample> sampleAt(double time, boolean mirror) {
            if (samples.isEmpty()) {
                return Optional.empty();
            }

            // Clamp time to valid range
            time = Math.max(0, Math.min(time, totalTime));

            // Find surrounding samples for interpolation
            TrajectorySample before = samples.get(0);
            TrajectorySample after = samples.get(0);

            for (TrajectorySample sample : samples) {
                if (sample.timestamp <= time) {
                    before = sample;
                } else {
                    after = sample;
                    break;
                }
            }

            // Linear interpolation
            double t = (before.timestamp == after.timestamp) ? 0
                    : (time - before.timestamp) / (after.timestamp - before.timestamp);

            TrajectorySample interpolated = new TrajectorySample(
                    time,
                    lerp(before.x, after.x, t),
                    lerp(before.y, after.y, t),
                    lerpAngle(before.heading, after.heading, t),
                    lerp(before.vx, after.vx, t),
                    lerp(before.vy, after.vy, t),
                    lerp(before.omega, after.omega, t));

            return Optional.of(mirror ? interpolated.mirror() : interpolated);
        }

        private double lerp(double a, double b, double t) {
            return a + (b - a) * t;
        }

        private double lerpAngle(double a, double b, double t) {
            // Handle angle wrapping
            double diff = b - a;
            while (diff > Math.PI)
                diff -= 2 * Math.PI;
            while (diff < -Math.PI)
                diff += 2 * Math.PI;
            return a + diff * t;
        }
    }

    /**
     * Loads all Choreo trajectories from the deploy directory.
     * 
     * <p>
     * This method should be called once during robot initialization (in
     * RobotContainer
     * or Robot.java). It recursively scans the choreo deploy directory for .traj
     * files
     * and loads them into the path registry.
     */
    public static void loadAllPaths() {
        if (pathsLoaded) {
            Logger.recordOutput("Auto/PathLoader", "Paths already loaded, skipping");
            return;
        }

        // Try multiple possible locations for Choreo paths
        String[] possiblePaths = {
                "choreo",
                "autos/Choreo Paths",
                "Choreo Paths"
        };

        int totalLoaded = 0;
        for (String path : possiblePaths) {
            File choreoDir = new File(Filesystem.getDeployDirectory(), path);
            if (choreoDir.exists() && choreoDir.isDirectory()) {
                totalLoaded += loadPathsFromDirectory(choreoDir);
            }
        }

        // Also try to load from the source location for simulation
        File srcChoreoDir = new File("src/main/java/frc/robot/Autos/Choreo Paths");
        if (srcChoreoDir.exists() && srcChoreoDir.isDirectory()) {
            totalLoaded += loadPathsFromDirectory(srcChoreoDir);
        }

        pathsLoaded = true;
        Logger.recordOutput("Auto/PathLoader/LoadedCount", totalLoaded);
        Logger.recordOutput("Auto/PathLoader/Status", "Loaded " + totalLoaded + " Choreo paths");
    }

    /**
     * Recursively loads paths from a directory.
     */
    private static int loadPathsFromDirectory(File directory) {
        int count = 0;
        File[] files = directory.listFiles();

        if (files == null) {
            return 0;
        }

        ObjectMapper mapper = new ObjectMapper();

        for (File file : files) {
            if (file.isDirectory()) {
                count += loadPathsFromDirectory(file);
            } else if (file.getName().endsWith(".traj")) {
                String pathName = file.getName().replace(".traj", "");
                try {
                    ChoreoTrajectory trajectory = loadTrajectoryFromFile(file, pathName, mapper);
                    if (trajectory != null) {
                        pathRegistry.put(pathName, trajectory);
                        count++;
                        Logger.recordOutput("Auto/PathLoader/Loaded/" + pathName, true);
                    }
                } catch (Exception e) {
                    Logger.recordOutput("Auto/PathLoader/Error/" + pathName, e.getMessage());
                }
            }
        }

        return count;
    }

    /**
     * Loads a trajectory from a .traj JSON file.
     */
    private static ChoreoTrajectory loadTrajectoryFromFile(File file, String name, ObjectMapper mapper) {
        try {
            JsonNode root = mapper.readTree(file);
            JsonNode trajectory = root.get("trajectory");

            if (trajectory == null) {
                Logger.recordOutput("Auto/PathLoader/Warning/" + name, "No trajectory node found");
                return createFromWaypoints(root, name);
            }

            JsonNode samples = trajectory.get("samples");
            if (samples == null || !samples.isArray() || samples.size() == 0) {
                Logger.recordOutput("Auto/PathLoader/Warning/" + name, "No samples found, using waypoints");
                return createFromWaypoints(root, name);
            }

            List<TrajectorySample> sampleList = new ArrayList<>();
            for (JsonNode sample : samples) {
                double timestamp = sample.get("t").asDouble();
                double x = sample.get("x").asDouble();
                double y = sample.get("y").asDouble();
                double heading = sample.get("heading").asDouble();
                double vx = sample.has("vx") ? sample.get("vx").asDouble() : 0;
                double vy = sample.has("vy") ? sample.get("vy").asDouble() : 0;
                double omega = sample.has("omega") ? sample.get("omega").asDouble() : 0;

                sampleList.add(new TrajectorySample(timestamp, x, y, heading, vx, vy, omega));
            }

            return new ChoreoTrajectory(name, sampleList);

        } catch (IOException e) {
            Logger.recordOutput("Auto/PathLoader/Error/" + name, "Failed to parse: " + e.getMessage());
            return null;
        }
    }

    /**
     * Creates a simple trajectory from waypoints when samples aren't available.
     */
    private static ChoreoTrajectory createFromWaypoints(JsonNode root, String name) {
        JsonNode params = root.get("params");
        if (params == null) {
            return null;
        }

        JsonNode waypoints = params.get("waypoints");
        if (waypoints == null || !waypoints.isArray() || waypoints.size() < 2) {
            return null;
        }

        List<TrajectorySample> samples = new ArrayList<>();
        double time = 0;
        double timePerWaypoint = 1.0; // Estimate 1 second between waypoints

        for (JsonNode wp : waypoints) {
            JsonNode xNode = wp.get("x");
            JsonNode yNode = wp.get("y");
            JsonNode headingNode = wp.get("heading");

            double x = xNode.has("val") ? xNode.get("val").asDouble() : xNode.asDouble();
            double y = yNode.has("val") ? yNode.get("val").asDouble() : yNode.asDouble();
            double heading = headingNode.has("val") ? headingNode.get("val").asDouble() : headingNode.asDouble();

            samples.add(new TrajectorySample(time, x, y, heading, 0, 0, 0));
            time += timePerWaypoint;
        }

        return new ChoreoTrajectory(name, samples);
    }

    // ==================== PATH LOOKUP ====================

    /**
     * Gets a trajectory by name.
     * 
     * @param pathName Name of the path (without .traj extension)
     * @return Optional containing the trajectory, or empty if not found
     */
    public static Optional<ChoreoTrajectory> getPath(String pathName) {
        if (!pathsLoaded) {
            Logger.recordOutput("Auto/PathLookup/Error", "Paths not loaded! Call loadAllPaths() first.");
            return Optional.empty();
        }

        ChoreoTrajectory trajectory = pathRegistry.get(pathName);
        if (trajectory == null) {
            Logger.recordOutput("Auto/PathLookup/NotFound", pathName);
            return Optional.empty();
        }

        return Optional.of(trajectory);
    }

    /**
     * Finds the best path to reach a target pose from the current robot pose.
     */
    public static Optional<String> findNearestPath(Pose2d currentPose, Pose2d targetPose) {
        if (!pathsLoaded || pathRegistry.isEmpty()) {
            return Optional.empty();
        }

        String bestPath = null;
        double bestScore = Double.MAX_VALUE;

        Pose2d searchPose = maybeFlipPose(currentPose);
        Pose2d searchTarget = maybeFlipPose(targetPose);

        for (Map.Entry<String, ChoreoTrajectory> entry : pathRegistry.entrySet()) {
            String pathName = entry.getKey();
            ChoreoTrajectory trajectory = entry.getValue();

            Optional<TrajectorySample> initialSample = trajectory.getInitialSample();
            Optional<TrajectorySample> finalSample = trajectory.getFinalSample();

            if (initialSample.isEmpty() || finalSample.isEmpty()) {
                continue;
            }

            Pose2d pathStart = initialSample.get().getPose();
            Pose2d pathEnd = finalSample.get().getPose();

            double startDistance = searchPose.getTranslation().getDistance(pathStart.getTranslation());

            if (startDistance > MAX_PATH_START_DISTANCE) {
                continue;
            }

            double endDistance = pathEnd.getTranslation().getDistance(searchTarget.getTranslation());
            double score = startDistance * 2.0 + endDistance;

            if (score < bestScore) {
                bestScore = score;
                bestPath = pathName;
            }
        }

        if (bestPath != null) {
            Logger.recordOutput("Auto/PathLookup/Found", bestPath);
            Logger.recordOutput("Auto/PathLookup/Score", bestScore);
        }

        return Optional.ofNullable(bestPath);
    }

    /**
     * Gets all loaded path names.
     */
    public static String[] getAllPathNames() {
        return pathRegistry.keySet().toArray(new String[0]);
    }

    /**
     * Checks if a specific path is loaded.
     */
    public static boolean hasPath(String pathName) {
        return pathRegistry.containsKey(pathName);
    }

    /**
     * Mirrors a pose if the robot is on the red alliance.
     */
    public static Pose2d maybeFlipPose(Pose2d pose) {
        if (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red) {
            return new Pose2d(
                    FIELD_LENGTH - pose.getX(),
                    pose.getY(),
                    new Rotation2d(Math.PI - pose.getRotation().getRadians()));
        }
        return pose;
    }

    /**
     * Returns whether the robot should mirror paths (on red alliance).
     */
    public static boolean shouldMirrorPaths() {
        return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
    }
}
