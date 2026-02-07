package frc.robot.Autos;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.Autos.AutoConfig.ChoreoTrajectory;
import frc.robot.Autos.AutoConfig.TrajectorySample;
import org.littletonrobotics.junction.Logger;

import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;

/**
 * Runtime execution engine for autonomous paths with time awareness and path
 * gating.
 * 
 * <p>
 * This class provides:
 * <ul>
 * <li>Trajectory following using PID feedback</li>
 * <li>Path gating to prevent concurrent path execution</li>
 * <li>Time tracking for time-aware autonomous decisions</li>
 * <li>Dynamic path selection with validation</li>
 * </ul>
 * 
 * <p>
 * <b>Important:</b> Only one path can run at a time. Use
 * {@link #isPathActive()} to
 * check before scheduling dynamic paths.
 */
public class AutoExecutor {

    // ==================== PID CONTROLLERS ====================

    private final PIDController xController = new PIDController(10.0, 0.0, 0.0);
    private final PIDController yController = new PIDController(10.0, 0.0, 0.0);
    private final PIDController headingController = new PIDController(7.5, 0.0, 0.0);

    // ==================== STATE ====================

    /** Timer for tracking autonomous period. */
    private final Timer autoTimer = new Timer();

    /** Flag indicating if a path is currently being followed. */
    private volatile boolean pathActive = false;

    /** Name of the currently active path (for logging). */
    private String activePathName = "";

    /** Reference to the drive subsystem. */
    private final Drive drive;

    // ==================== CONSTRUCTOR ====================

    /**
     * Creates a new AutoExecutor.
     * 
     * @param drive The drive subsystem to use for trajectory following
     */
    public AutoExecutor(Drive drive) {
        this.drive = drive;
        headingController.enableContinuousInput(-Math.PI, Math.PI);
    }

    /**
     * Creates a new AutoExecutor using the global drive subsystem.
     */
    public AutoExecutor() {
        this(RobotState.getDrive());
    }

    /**
     * Starts the autonomous timer. Call this at the beginning of autonomous.
     */
    public void startAutoTimer() {
        autoTimer.reset();
        autoTimer.start();
        pathActive = false;
        activePathName = "";
        Logger.recordOutput("Auto/Timer/Started", true);
    }

    /**
     * Stops the autonomous timer. Call this at the end of autonomous.
     */
    public void stopAutoTimer() {
        autoTimer.stop();
        Logger.recordOutput("Auto/Timer/Stopped", true);
    }

    /**
     * Returns the time elapsed since the start of autonomous.
     */
    public double getTimeElapsed() {
        return autoTimer.get();
    }

    /**
     * Returns the time remaining in the autonomous period.
     */
    public double getTimeRemaining() {
        return Math.max(0, AutoConfig.AUTO_DURATION_SECONDS - autoTimer.get());
    }

    /**
     * Checks if there is enough time remaining for a given action.
     */
    public boolean hasTimeFor(double requiredTime) {
        return getTimeRemaining() >= requiredTime + AutoConfig.SAFETY_MARGIN_SECONDS;
    }

    /**
     * Returns whether a path is currently active.
     */
    public boolean isPathActive() {
        return pathActive;
    }

    /**
     * Gets the name of the currently active path.
     */
    public String getActivePathName() {
        return activePathName;
    }

    /**
     * Creates a command to follow a named Choreo path.
     * 
     * @param pathName Name of the Choreo path to follow
     * @return Command that follows the path, or a no-op if path not found
     */
    public Command followPath(String pathName) {
        Optional<ChoreoTrajectory> trajectoryOpt = AutoConfig.getPath(pathName);

        if (trajectoryOpt.isEmpty()) {
            Logger.recordOutput("Auto/FollowPath/Error", "Path not found: " + pathName);
            return Commands.none().withName("PathNotFound_" + pathName);
        }

        ChoreoTrajectory trajectory = trajectoryOpt.get();
        return createTrajectoryCommand(pathName, trajectory);
    }

    /**
     * Creates a command that dynamically selects and follows a path.
     * 
     * @param pathNameSupplier Supplier that returns the path name to follow
     * @return Command that selects and follows a path
     */
    public Command followPathDynamic(Supplier<String> pathNameSupplier) {
        return Commands.defer(() -> {
            if (pathActive) {
                Logger.recordOutput("Auto/DynamicPath/Blocked", "Path already active: " + activePathName);
                return Commands.none();
            }

            if (!hasTimeFor(AutoConfig.MIN_TIME_FOR_DYNAMIC_PATH)) {
                Logger.recordOutput("Auto/DynamicPath/Blocked", "Not enough time remaining");
                return Commands.none();
            }

            String pathName = pathNameSupplier.get();
            if (pathName == null || pathName.isEmpty()) {
                Logger.recordOutput("Auto/DynamicPath/Error", "No path selected");
                return Commands.none();
            }

            return followPath(pathName);
        }, Set.of(drive)).withName("DynamicPathFollow");
    }

    /**
     * Creates a command that finds and follows the best path to reach a target
     * pose.
     */
    public Command followPathToTarget(Pose2d targetPose) {
        return followPathDynamic(() -> {
            Pose2d currentPose = drive.getPose();
            Optional<String> bestPath = AutoConfig.findNearestPath(currentPose, targetPose);
            return bestPath.orElse("");
        }).withName("PathToTarget");
    }

    /**
     * Creates the actual trajectory-following command.
     */
    private Command createTrajectoryCommand(String pathName, ChoreoTrajectory trajectory) {
        Timer trajectoryTimer = new Timer();
        boolean mirror = AutoConfig.shouldMirrorPaths();
        double duration = trajectory.getTotalTime();

        return new FunctionalCommand(
                // Initialize
                () -> {
                    pathActive = true;
                    activePathName = pathName;
                    trajectoryTimer.reset();
                    trajectoryTimer.start();

                    // Reset PID controllers
                    xController.reset();
                    yController.reset();
                    headingController.reset();

                    Logger.recordOutput("Auto/Path/Started", pathName);
                    Logger.recordOutput("Auto/Path/Duration", duration);
                },
                // Execute
                () -> {
                    double time = trajectoryTimer.get();
                    Optional<TrajectorySample> sampleOpt = trajectory.sampleAt(time, mirror);

                    if (sampleOpt.isEmpty()) {
                        drive.stop();
                        return;
                    }

                    TrajectorySample sample = sampleOpt.get();
                    followSample(sample);

                    // Log progress
                    Logger.recordOutput("Auto/Path/Progress", time / duration);
                    Logger.recordOutput("Auto/Path/TargetPose", sample.getPose());
                },
                // End
                (interrupted) -> {
                    trajectoryTimer.stop();
                    pathActive = false;
                    activePathName = "";
                    drive.stop();

                    Logger.recordOutput("Auto/Path/Ended", pathName);
                    Logger.recordOutput("Auto/Path/Interrupted", interrupted);
                },
                // IsFinished
                () -> trajectoryTimer.get() >= duration,
                // Requirements
                drive).withName("FollowPath_" + pathName)
                .withTimeout(duration + 0.5); // Safety timeout
    }

    /**
     * Applies a trajectory sample to the drive subsystem using PID feedback.
     */
    private void followSample(TrajectorySample sample) {
        Pose2d currentPose = drive.getPose();

        // Calculate feedback corrections
        double xFeedback = xController.calculate(currentPose.getX(), sample.x);
        double yFeedback = yController.calculate(currentPose.getY(), sample.y);
        double headingFeedback = headingController.calculate(
                currentPose.getRotation().getRadians(),
                sample.heading);

        // Combine feedforward from trajectory with feedback corrections
        ChassisSpeeds speeds = new ChassisSpeeds(
                sample.vx + xFeedback,
                sample.vy + yFeedback,
                sample.omega + headingFeedback);

        // Apply to drivetrain (already field-relative from trajectory)
        drive.runVelocity(speeds);

        // Log for debugging
        Logger.recordOutput("Auto/FollowSample/Feedback/X", xFeedback);
        Logger.recordOutput("Auto/FollowSample/Feedback/Y", yFeedback);
        Logger.recordOutput("Auto/FollowSample/Feedback/Heading", headingFeedback);
    }

    /**
     * Creates a command that runs only if there is enough time remaining.
     */
    public Command withTimeCheck(double requiredTime, Command command) {
        return Commands.either(
                command,
                Commands.none().withName("TimeCheckFailed"),
                () -> hasTimeFor(requiredTime)).withName("TimeChecked_" + command.getName());
    }

    /**
     * Creates a command that runs only if no path is active.
     */
    public Command withPathGate(Command command) {
        return Commands.either(
                command,
                Commands.none().withName("PathGateBlocked"),
                () -> !isPathActive()).withName("Gated_" + command.getName());
    }
}
