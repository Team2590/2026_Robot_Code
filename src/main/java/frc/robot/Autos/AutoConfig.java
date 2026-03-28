package frc.robot.Autos;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import frc.robot.PhysicalConstants;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.localization.LocalizationConstants;

import org.littletonrobotics.junction.Logger;

import java.io.File;
import java.io.IOException;
import java.util.*;

/**
 * Configuration and path registry for the autonomous system.
 * 
 * <p>
 * Loads all Choreo paths at robot startup and provides lookup by name.
 * 
 * <p>
 * This implementation loads trajectory data directly from Choreo .traj JSON
 * files
 * without requiring the ChoreoLib vendor dependency.
 * 
 * <p>
 * <b>Usage:</b> Call {@link #loadAllPaths()} once during robot initialization,
 * then use {@link #getPath(String)}.
 */
public final class AutoConfig {

    /** Map of path names to loaded trajectories. */
    private static final Map<String, ChoreoTrajectory> pathRegistry = new HashMap<>();

    /** Flag indicating if paths have been loaded. */
    private static boolean pathsLoaded = false;

    /** Field length in meters. */
    private static final double FIELD_LENGTH = PhysicalConstants.FIELD_LENGTH;
    private static final double FIELD_WIDTH = PhysicalConstants.FIELD_WIDTH;
    private static final double ROBOT_MASS_KG = PhysicalConstants.ROBOT_MASS_KG;
    private static final double ROBOT_MOI = PhysicalConstants.ROBOT_MOI;
    private static final double DEFAULT_WHEEL_COF = PhysicalConstants.DEFAULT_WHEEL_COF;

    private static boolean autoBuilderConfigured = false;

    public static class TimedAction {
        public final double startTimeSec;
        public final double endTimeSec;
        public final Command command;

        public TimedAction(double startTimeSec, double endTimeSec, Command command) {
            this.startTimeSec = startTimeSec;
            this.endTimeSec = endTimeSec;
            this.command = command;
        }
    }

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
                    FIELD_WIDTH - y,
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
        private final List<Double> waypointTimes;
        private final double totalTime;

        public ChoreoTrajectory(String name, List<TrajectorySample> samples, List<Double> waypointTimes) {
            this.name = name;
            this.samples = samples;
            this.waypointTimes = waypointTimes;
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

        public List<Double> getWaypointTimes() {
            return waypointTimes;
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

        // Also try to load from the source location for simulation and deploy directory
        File srcChoreoDir = new File("src/main/java/frc/robot/Autos/Choreo Paths");
        if (srcChoreoDir.exists() && srcChoreoDir.isDirectory()) {
            totalLoaded += loadPathsFromDirectory(srcChoreoDir);
        }

        File deployChoreoDir = new File("src/main/deploy/choreo");
        if (deployChoreoDir.exists() && deployChoreoDir.isDirectory()) {
            totalLoaded += loadPathsFromDirectory(deployChoreoDir);
        }

        pathsLoaded = true;
        Logger.recordOutput("Auto/PathLoader/LoadedCount", totalLoaded);
        Logger.recordOutput("Auto/PathLoader/Status", "Loaded " + totalLoaded + " Choreo paths");
    }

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

            List<Double> waypointTimes = new ArrayList<>();
            JsonNode waypointTimesNode = trajectory.get("waypoints");
            if (waypointTimesNode != null && waypointTimesNode.isArray()) {
                for (JsonNode wpTime : waypointTimesNode) {
                    waypointTimes.add(wpTime.asDouble());
                }
            }

            return new ChoreoTrajectory(name, sampleList, waypointTimes);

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
        List<Double> waypointTimes = new ArrayList<>();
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
            waypointTimes.add(time);
            time += timePerWaypoint;
        }

        return new ChoreoTrajectory(name, samples, waypointTimes);
    }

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
     * Maps a blue-side field pose to the current alliance (rotational flip on red, same as
     * PathPlanner default).
     */
    public static Pose2d maybeFlipPose(Pose2d pose) {
        if (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red) {
            return new Pose2d(
                    FIELD_LENGTH - pose.getX(),
                    FIELD_WIDTH - pose.getY(),
                    pose.getRotation().minus(Rotation2d.kPi));
        }
        return pose;
    }

    /**
     * Returns whether the robot should mirror paths (on red alliance).
     */
    public static boolean shouldMirrorPaths() {
        return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
    }

    public static void configureAutoBuilder() {
        if (autoBuilderConfigured) {
            Logger.recordOutput("Auto/AutoBuilder/Status", "Already configured");
            return;
        }

        try {
            RobotConfig robotConfig = loadRobotConfig();
            PPHolonomicDriveController controller = new PPHolonomicDriveController(
                    new PIDConstants(5.0, 0.0, 0.0),
                    new PIDConstants(4.0, 0.0, 0.0));

            AutoBuilder.configure(
                    () -> RobotState.getDrive().getPose(),
                    (pose) -> RobotState.getDrive().setPose(pose),
                    RobotState.getDrive()::getChassisSpeeds,
                    RobotState.getDrive()::runVelocity,
                    controller,
                    robotConfig,
                    AutoConfig::shouldMirrorPaths,
                    RobotState.getDrive());

            autoBuilderConfigured = true;
            Logger.recordOutput("Auto/AutoBuilder/Configured", true);
        } catch (Exception e) {
            Logger.recordOutput("Auto/AutoBuilder/Error", e.getMessage());
        }
    }

    private static RobotConfig loadRobotConfig() {
        try {
            RobotConfig guiConfig = RobotConfig.fromGUISettings();
            if (guiConfig.hasValidConfig()) {
                Logger.recordOutput("Auto/AutoBuilder/RobotConfig", "GUI");
                return guiConfig;
            }
            Logger.recordOutput("Auto/AutoBuilder/RobotConfig", "GUI invalid, using fallback");
        } catch (Exception e) {
            Logger.recordOutput("Auto/AutoBuilder/RobotConfig", "GUI load failed, using fallback");
        }

        return buildRobotConfigFallback();
    }

    private static RobotConfig buildRobotConfigFallback() {
        var constants = RobotState.getConstantsWrapper();
        var fl = constants.getFrontLeft();

        double wheelRadius = fl.WheelRadius;
        double maxSpeedMps = constants.getKSpeedAt12Volts().in(edu.wpi.first.units.Units.MetersPerSecond);
        double driveGearing = fl.DriveMotorGearRatio;
        double driveCurrentLimit = fl.SlipCurrent;

        ModuleConfig moduleConfig = new ModuleConfig(
                wheelRadius,
                maxSpeedMps,
                DEFAULT_WHEEL_COF,
                DCMotor.getFalcon500(1),
                driveGearing,
                driveCurrentLimit,
                1);

        Translation2d[] moduleOffsets = Drive.getModuleTranslations();
        return new RobotConfig(ROBOT_MASS_KG, ROBOT_MOI, moduleConfig, moduleOffsets);
    }

    public static Optional<Command> buildChoreoAuto(String trajectoryName) {
        try {
            Optional<ChoreoTrajectory> loaded = getPath(trajectoryName);
            if (loaded.isPresent() && loaded.get().getSamples().isEmpty()) {
                Logger.recordOutput("Auto/Choreo/EmptySamples/" + trajectoryName, true);
                return Optional.empty();
            }
            PathPlannerPath path = PathPlannerPath.fromChoreoTrajectory(trajectoryName);
            if (path.numPoints() == 0) {
                Logger.recordOutput("Auto/Choreo/EmptyPath/" + trajectoryName, true);
                return Optional.empty();
            }
            Pose2d startPose = path.getStartingHolonomicPose().orElse(path.getStartingDifferentialPose());
            Command reset = resetOdomAndQuest(startPose);
            Command follow = AutoBuilder.followPath(path);
            return Optional.of(Commands.sequence(reset, follow).withName("FollowChoreo_" + trajectoryName));
        } catch (IOException | org.json.simple.parser.ParseException | RuntimeException e) {
            Logger.recordOutput("Auto/Choreo/LoadError/" + trajectoryName, e.getMessage());
            return buildChoreoAutoWithTimedActionsFromSamples(trajectoryName, List.of());
        }
    }

    public static Optional<Command> buildChoreoAutoWithTimedActions(
            String trajectoryName,
            List<TimedAction> timedActions) {
        Optional<ChoreoTrajectory> loaded = getPath(trajectoryName);
        if (loaded.isPresent() && loaded.get().getSamples().isEmpty()) {
            Logger.recordOutput("Auto/Choreo/EmptySamples/" + trajectoryName, true);
            return Optional.empty();
        }

        // Step 1: Try loading PathPlanner path BEFORE any command composition
        PathPlannerPath ppPath = null;
        try {
            ppPath = PathPlannerPath.fromChoreoTrajectory(trajectoryName);
            if (ppPath.numPoints() == 0) {
                ppPath = null;
            }
        } catch (IOException | org.json.simple.parser.ParseException | RuntimeException e) {
            Logger.recordOutput("Auto/Choreo/LoadError/" + trajectoryName, e.getMessage());
        }

        if (ppPath == null) {
            return buildChoreoAutoWithTimedActionsFromSamples(trajectoryName, timedActions);
        }

        Pose2d startPose = ppPath.getStartingHolonomicPose().orElse(ppPath.getStartingDifferentialPose());
        Command reset = resetOdomAndQuest(startPose);
        Command follow = AutoBuilder.followPath(ppPath);

        if (timedActions == null || timedActions.isEmpty()) {
            return Optional.of(Commands.sequence(reset, follow).withName("FollowChoreo_" + trajectoryName));
        }

        Command actionsCommand = buildTimedActionsCommand(timedActions);
        Command auto = Commands.sequence(
                reset,
                Commands.deadline(follow, actionsCommand))
                .withName("FollowChoreo_" + trajectoryName);
        return Optional.of(auto);
    }

    private static Optional<Command> buildChoreoAutoWithTimedActionsFromSamples(
            String trajectoryName,
            List<TimedAction> timedActions) {
        Optional<ChoreoTrajectory> trajectoryOpt = getPath(trajectoryName);
        if (trajectoryOpt.isEmpty()) {
            Logger.recordOutput("Auto/Choreo/PathNotFound/" + trajectoryName, true);
            return Optional.empty();
        }

        ChoreoTrajectory trajectory = trajectoryOpt.get();
        List<TrajectorySample> samples = trajectory.getSamples();
        if (samples.isEmpty()) {
            Logger.recordOutput("Auto/Choreo/EmptySamples/" + trajectoryName, true);
            return Optional.empty();
        }

        Command reset = resetOdomAndQuest(samples.get(0).getPose());

        Command follow = new AutoExecutor().followPath(trajectoryName);

        if (timedActions == null || timedActions.isEmpty()) {
            return Optional.of(Commands.sequence(reset, follow).withName("FollowChoreo_" + trajectoryName));
        }

        Command actionsCommand = buildTimedActionsCommand(timedActions);
        Command auto = Commands.sequence(
                reset,
                Commands.deadline(follow, actionsCommand))
                .withName("FollowChoreo_" + trajectoryName);
        return Optional.of(auto);
    }

    private static Command buildTimedActionsCommand(List<TimedAction> timedActions) {
        timedActions.sort(Comparator.comparingDouble(a -> a.startTimeSec));
        boolean[] started = new boolean[timedActions.size()];
        boolean[] ended = new boolean[timedActions.size()];
        Timer actionTimer = new Timer();

        return new FunctionalCommand(
                () -> {
                    actionTimer.reset();
                    actionTimer.start();
                    for (int i = 0; i < started.length; i++) {
                        started[i] = false;
                        ended[i] = false;
                    }
                    Logger.recordOutput("Auto/TimedActions/Count", timedActions.size());
                },
                () -> {
                    double t = actionTimer.get();
                    for (int i = 0; i < timedActions.size(); i++) {
                        TimedAction action = timedActions.get(i);
                        if (t >= action.startTimeSec && t < action.endTimeSec) {
                            if (!started[i]) {
                                action.command.initialize();
                                started[i] = true;
                                Logger.recordOutput("Auto/TimedActions/Started/" + i, t);
                            }
                            action.command.execute();
                        } else if (started[i] && !ended[i]) {
                            action.command.end(false);
                            ended[i] = true;
                            Logger.recordOutput("Auto/TimedActions/Ended/" + i, t);
                        }
                    }
                },
                (interrupted) -> {
                    actionTimer.stop();
                    for (int i = 0; i < timedActions.size(); i++) {
                        if (started[i] && !ended[i]) {
                            timedActions.get(i).command.end(interrupted);
                            ended[i] = true;
                        }
                    }
                    Logger.recordOutput("Auto/TimedActions/AllEnded", true);
                },
                () -> false
        ).withName("TimedActions");
    }

    /**
     * Resets odometry and Quest to the trajectory start. {@code startPoseBlueSide} must be the
     * as-authored (blue alliance) pose; alliance is read from DriverStation when this command runs.
     */
    private static Command resetOdomAndQuest(Pose2d startPoseBlueSide) {
        return Commands.runOnce(
                () -> {
                    Pose2d pose = maybeFlipPose(startPoseBlueSide);
                    RobotState.getDrive().setPose(pose);
                    RobotState.getLocalization().setQuestPose(new Pose3d(pose));
                },
                RobotState.getDrive());
    }
}
