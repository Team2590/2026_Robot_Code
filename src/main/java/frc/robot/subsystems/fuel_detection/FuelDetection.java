package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.RobotState;
import frc.robot.subsystems.localization.Localization;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class FuelDetection extends SubsystemBase {
    private final FuelDetectionIO[] io;
    private final FuelDetectionIOInputsAutoLogged[] inputs;

    private Transform2d currentBestEffectiveFuelTransform = new Transform2d(); // New field for continuous update
    private Pose2d currentBestEffectiveFuelPose = null;
    private final List<Pose3d> allSeenFuelPoses = new ArrayList<>();

    public FuelDetection(FuelDetectionIO... fuelDetectionIOs) { // Modified constructor
        this.io = new FuelDetectionIO[fuelDetectionIOs.length];
        this.inputs = new FuelDetectionIOInputsAutoLogged[io.length];

        // Add camera IOs to the array
        int ioIndex = 0;
        for (FuelDetectionIO cameraIO : fuelDetectionIOs) {
            this.io[ioIndex] = cameraIO;
            this.inputs[ioIndex] = new FuelDetectionIOInputsAutoLogged();
            ioIndex++;
        }
    }

    /**
     * Gets a supplier that provides the most effective fuel target to pursue next.
     * The calculation is performed continuously in the {@code periodic()} method.
     *
     * @return A Supplier that provides the Pose2d of the most effective target, or null if no targets are visible.
     */
    public Pose2d getMostEffectiveFuelTargetSupplier() {
        return currentBestEffectiveFuelPose;
    }

    /** Returns the pose of the best-seen fuel piece across all cameras. */
    public Pose2d getBestFuelPose() {
        for (var currentInputs : inputs) {
            if (currentInputs.bestFuelPose != null && !currentInputs.bestFuelPose.equals(new Pose3d())) {
                // Convert Pose3d to Pose2d
                return new Pose2d(currentInputs.bestFuelPose.getX(), currentInputs.bestFuelPose.getY(), new Rotation2d(currentInputs.bestFuelPose.getRotation().getZ()));
            }
        }
        return null; // No change here, null is fine if no best pose is found
    }

    /** Returns a list of all unique fuel poses seen across all cameras. */
    public List<Pose3d> getSeenFuelPoses() {
        return allSeenFuelPoses;
    }

    @Override
    public void periodic() {
        allSeenFuelPoses.clear();
        Set<Pose3d> uniquePoses = new HashSet<>();

        for (int i = 0; i < io.length; i++) {
            io[i].updateInputs(inputs[i]);
            Logger.processInputs("FuelDetection/Camera" + i, inputs[i]);
            if (inputs[i].seenFuelPoses != null) {
                uniquePoses.addAll(Arrays.asList(inputs[i].seenFuelPoses));
            }
        }

        allSeenFuelPoses.addAll(uniquePoses);

        // Log aggregated data
        Logger.recordOutput("FuelDetection/TotalUniqueFuels", allSeenFuelPoses.size());
        Logger.recordOutput("FuelDetection/SeenFuelPoses", allSeenFuelPoses.toArray(new Pose3d[0]));
        
        // For compatibility with old logging, log the best overall pose
        Pose2d bestPose = getBestFuelPose(); // Changed type to Pose2d
        if (bestPose != null) {
            Logger.recordOutput("FuelDetection/BestFuelPose", bestPose); // Logs Pose2d
        }

        // --- Calculate and log the best effective fuel target ---
        Pose2d robotPose = RobotState.getDrive().getPose(); // Use the localization field here
        List<Pose3d> targets = getSeenFuelPoses();
        
        Pose2d bestTarget = null;
        double maxEffectiveness = -1.0;

        final double timeToAcquire = 1.0 / FuelDetectionConstants.INTAKE_SPEED_PIECES_PER_SECOND;

        for (Pose3d target3d : targets) {
            Pose2d target = new Pose2d(target3d.getX(), target3d.getY(), new Rotation2d(target3d.getRotation().getZ()));
            double distance = robotPose.getTranslation().getDistance(target.getTranslation());
            
            double timeToTravel = distance / FuelDetectionConstants.ROBOT_AVERAGE_SPEED_METERS_PER_SECOND;
            double totalTimeCost = timeToTravel + timeToAcquire;
            double effectiveness = 1.0 / totalTimeCost;

            if (effectiveness > maxEffectiveness) {
                maxEffectiveness = effectiveness;
                bestTarget = target;
            }
        }
        // Update the field and log
        currentBestEffectiveFuelPose = bestTarget;
        currentBestEffectiveFuelTransform = (bestTarget != null) ? new Transform2d(new Pose2d(), bestTarget) : new Transform2d();
        Logger.recordOutput("FuelDetection/BestEffectiveFuelTransform", currentBestEffectiveFuelTransform);
    }
}
