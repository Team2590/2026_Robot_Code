package frc.robot.Autos;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.FieldConstants;
import frc.robot.PhysicalConstants;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;
import java.util.function.Supplier;

public final class PathManager {

    public static final PathConstraints STANDARD_CONSTRAINTS = new PathConstraints(
            4.0,
            3.0,
            Units.degreesToRadians(540),
            Units.degreesToRadians(720));

    public static final PathConstraints FAST_CONSTRAINTS = new PathConstraints(
            5.0,
            4.0,
            Units.degreesToRadians(720),
            Units.degreesToRadians(900));

    public static final PathConstraints PRECISE_CONSTRAINTS = new PathConstraints(
            2.0,
            2.0,
            Units.degreesToRadians(360),
            Units.degreesToRadians(540));

    public static final Pose2d BLUE_HUB = new Pose2d(
            FieldConstants.Blue.HUB_CENTER_X + 1.0,
            FieldConstants.Blue.HUB_CENTER_Y,
            Rotation2d.fromDegrees(180));

    public static final Pose2d BLUE_CLIMB = new Pose2d(
            FieldConstants.Blue.CLIMB_CENTER_X,
            FieldConstants.Blue.CLIMB_CENTER_Y,
            Rotation2d.fromDegrees(0));

    public static final Pose2d BLUE_DEPOT = new Pose2d(
            FieldConstants.Blue.DEPOT_X + 1.0,
            FieldConstants.Blue.DEPOT_Y,
            Rotation2d.fromDegrees(-90));

    public static final Pose2d NEUTRAL_CENTER = new Pose2d(
            PhysicalConstants.FIELD_LENGTH / 2.0,
            PhysicalConstants.FIELD_WIDTH / 2.0,
            Rotation2d.fromDegrees(0));

    public static final Pose2d NEUTRAL_LEFT = new Pose2d(
            PhysicalConstants.FIELD_LENGTH / 2.0,
            PhysicalConstants.FIELD_WIDTH - 1.5,
            Rotation2d.fromDegrees(90));

    public static final Pose2d NEUTRAL_RIGHT = new Pose2d(
            PhysicalConstants.FIELD_LENGTH / 2.0,
            1.5,
            Rotation2d.fromDegrees(-90));

    private static boolean initialized = false;

    private static boolean pathplannerAvailable = false;

    private PathManager() {
    }

    public static void initialize() {
        if (initialized) {
            Logger.recordOutput("PathManager/Status", "Already initialized");
            return;
        }

        try {
            pathplannerAvailable = AutoBuilder.isConfigured();
        } catch (Exception e) {
            pathplannerAvailable = false;
            Logger.recordOutput("PathManager/Error", "AutoBuilder not configured: " + e.getMessage());
        }

        initialized = true;
        Logger.recordOutput("PathManager/Status", "Initialized");
        Logger.recordOutput("PathManager/PathPlannerAvailable", pathplannerAvailable);
    }

    public static Command pathfindToPose(Pose2d target) {
        return pathfindToPose(target, 0.0, STANDARD_CONSTRAINTS);
    }

    public static Command pathfindToPose(Pose2d target, double endVelocityMps) {
        return pathfindToPose(target, endVelocityMps, STANDARD_CONSTRAINTS);
    }

    public static Command pathfindToPose(Pose2d target, double endVelocityMps, PathConstraints constraints) {
        Pose2d flippedTarget = flipForAlliance(target);

        Logger.recordOutput("PathManager/Target", flippedTarget);

        if (pathplannerAvailable) {
            Logger.recordOutput("PathManager/Mode", "PathPlanner");
            return AutoBuilder.pathfindToPose(flippedTarget, constraints, endVelocityMps)
                    .beforeStarting(() -> Logger.recordOutput("PathManager/Active", true))
                    .finallyDo(() -> Logger.recordOutput("PathManager/Active", false))
                    .withName("Pathfind_" + formatPose(flippedTarget));
        } else {
            Logger.recordOutput("PathManager/Mode", "Fallback PID");
            return driveToPoseFallback(flippedTarget) // Changed to directly pass Pose2d
                    .beforeStarting(() -> Logger.recordOutput("PathManager/Active", true))
                    .finallyDo(() -> Logger.recordOutput("PathManager/Active", false))
                    .withName("DriveTo_" + formatPose(flippedTarget));
        }
    }

    public static Command driveToPoseFallback(Pose2d targetPose) { // Changed signature
        ProfiledPIDController xController = new ProfiledPIDController(
                5.0, 0, 0, new TrapezoidProfile.Constraints(4.0, 3.0));
        ProfiledPIDController yController = new ProfiledPIDController(
                5.0, 0, 0, new TrapezoidProfile.Constraints(4.0, 3.0));
        ProfiledPIDController thetaController = new ProfiledPIDController(
                5.0, 0, 0, new TrapezoidProfile.Constraints(Math.PI * 2, Math.PI * 2));
        thetaController.enableContinuousInput(-Math.PI, Math.PI);

        return Commands.run(() -> {
            Pose2d currentPose = RobotState.getDrive().getPose();
            // Pose2d targetPose = targetSupplier.get(); // Removed dynamic access

            double xSpeed = xController.calculate(currentPose.getX(), targetPose.getX());
            double ySpeed = yController.calculate(currentPose.getY(), targetPose.getY());
            double thetaSpeed = thetaController.calculate(
                    currentPose.getRotation().getRadians(),
                    targetPose.getRotation().getRadians());

            ChassisSpeeds fieldSpeeds = new ChassisSpeeds(xSpeed, ySpeed, thetaSpeed);
            ChassisSpeeds robotSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                    fieldSpeeds, currentPose.getRotation());

            RobotState.getDrive().runVelocity(robotSpeeds);
        }, RobotState.getDrive())
                .beforeStarting(() -> {
                    Pose2d current = RobotState.getDrive().getPose();
                    xController.reset(current.getX());
                    yController.reset(current.getY());
                    thetaController.reset(current.getRotation().getRadians());
                })
                .until(() -> {
                    Pose2d currentPose = RobotState.getDrive().getPose();
                    // Pose2d targetPose = targetSupplier.get(); // Removed dynamic access
                    double positionError = currentPose.getTranslation().getDistance(targetPose.getTranslation());
                    double rotationError = Math.abs(
                            currentPose.getRotation().minus(targetPose.getRotation()).getRadians());
                    return positionError < 0.1 && rotationError < Math.toRadians(3);
                })
                .finallyDo(() -> RobotState.getDrive().runVelocity(new ChassisSpeeds()));
    }

    /**
     * Creates a command to drive to the Hub scoring position.
     */
    public static Command pathfindToHub() {
        Logger.recordOutput("PathManager/Destination", "Hub");
        return pathfindToPose(BLUE_HUB, 0.0, PRECISE_CONSTRAINTS);
    }

    /**
     * Creates a command to drive to the Climb position.
     */
    public static Command pathfindToClimb() {
        Logger.recordOutput("PathManager/Destination", "Climb");
        return pathfindToPose(BLUE_CLIMB, 0.0, FAST_CONSTRAINTS);
    }

    /**
     * Creates a command to drive to the Depot (human player station).
     */
    public static Command pathfindToDepot() {
        Logger.recordOutput("PathManager/Destination", "Depot");
        return pathfindToPose(BLUE_DEPOT, 0.0, STANDARD_CONSTRAINTS);
    }

    /**
     * Creates a command to drive to the center of the Neutral Zone.
     */
    public static Command pathfindToNeutralZone() {
        Logger.recordOutput("PathManager/Destination", "NeutralCenter");
        return pathfindToPose(NEUTRAL_CENTER, 0.0, STANDARD_CONSTRAINTS);
    }

    // New method for pathfinding to Neutral Center with a direct name, since "NeutralZone" is too generic
    public static Command pathfindToNeutralCenter() {
        Logger.recordOutput("PathManager/Destination", "NeutralCenter");
        return pathfindToPose(NEUTRAL_CENTER, 0.0, STANDARD_CONSTRAINTS);
    }

    /**
     * Creates a command to drive to the left side of the Neutral Zone.
     */
    public static Command pathfindToNeutralLeft() {
        Logger.recordOutput("PathManager/Destination", "NeutralLeft");
        return pathfindToPose(NEUTRAL_LEFT, 0.0, STANDARD_CONSTRAINTS);
    }

    /**
     * Creates a command to drive to the right side of the Neutral Zone.
     */
    public static Command pathfindToNeutralRight() {
        Logger.recordOutput("PathManager/Destination", "NeutralRight");
        return pathfindToPose(NEUTRAL_RIGHT, 0.0, STANDARD_CONSTRAINTS);
    }

    /**
     * Flips a pose for red alliance if necessary.
     */
    private static Pose2d flipForAlliance(Pose2d pose) {
        if (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red) {
            return new Pose2d(
                    PhysicalConstants.FIELD_LENGTH - pose.getX(),
                    pose.getY(),
                    new Rotation2d(Math.PI - pose.getRotation().getRadians()));
        }
        return pose;
    }

    /**
     * Returns whether currently on red alliance.
     */
    public static boolean isRedAlliance() {
        return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
    }

    /**
     * Formats a pose for logging/naming.
     */
    private static String formatPose(Pose2d pose) {
        return String.format("(%.1f,%.1f)", pose.getX(), pose.getY());
    }
    /**
     * Dynamically pathfinds to a visible game piece.
     * Uses 'defer' to ensure we only look for the piece when this command starts.
     */
    public static Command pathfindToVisibleObject() {
        return Commands.defer(() -> {
            // Ask the vision system for the piece's location
            Pose2d target = RobotState.getVision().getFuel();

            if (target != null) {
                // If found, generate a live path to that spot
                return pathfindToPose(target, 0.0, FAST_CONSTRAINTS);
            } else {
                // If NOT found, drive to the center of the field as a fallback
                return pathfindToNeutralCenter();
            }
        }, java.util.Set.of());
    }
}
