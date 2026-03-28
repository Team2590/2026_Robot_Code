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
 * Runtime execution engine for autonomous paths.
 * 
 * <p>
 * This class provides:
 * <ul>
 * <li>Trajectory following using PID feedback</li>
 * </ul>
 */
public class AutoExecutor {

    private final PIDController xController = new PIDController(10.0, 0.0, 0.0);
    private final PIDController yController = new PIDController(10.0, 0.0, 0.0);
    private final PIDController headingController = new PIDController(7.5, 0.0, 0.0);
    private final Drive drive;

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
     * Creates the actual trajectory-following command.
     */
    private Command createTrajectoryCommand(String pathName, ChoreoTrajectory trajectory) {
        Timer trajectoryTimer = new Timer(); // Local timer for this specific command instance
        double duration = trajectory.getTotalTime();

        return new FunctionalCommand(
                // Initialize
                () -> {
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
                    Optional<TrajectorySample> sampleOpt =
                            trajectory.sampleAt(time, AutoConfig.shouldMirrorPaths());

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
        Pose2d currentPose = RobotState.getDrive().getPose();

        // Calculate feedback corrections
        double xFeedback = xController.calculate(currentPose.getX(), sample.x);
        double yFeedback = yController.calculate(currentPose.getY(), sample.y);
        double headingFeedback = headingController.calculate(
                currentPose.getRotation().getRadians(),
                sample.heading);

        // Combine feedforward from trajectory with feedback corrections (field-relative)
        // then convert to robot-relative for Drive.runVelocity()
        ChassisSpeeds speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                sample.vx + xFeedback,
                sample.vy + yFeedback,
                sample.omega + headingFeedback,
                currentPose.getRotation());

        drive.runVelocity(speeds);

        // Log for debugging
        Logger.recordOutput("Auto/FollowSample/Feedback/X", xFeedback);
        Logger.recordOutput("Auto/FollowSample/Feedback/Y", yFeedback);
        Logger.recordOutput("Auto/FollowSample/Feedback/Heading", headingFeedback);
    }
}
