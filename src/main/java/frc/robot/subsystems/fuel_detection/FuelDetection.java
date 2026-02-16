package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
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

    private Transform3d currentBestEffectiveFuelTransform = new Transform3d(); // New field for continuous update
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
     * @return A Supplier that provides the Transform3d of the most effective target, or a new Transform3d() if no targets are visible.
     */
    public Supplier<Transform3d> getMostEffectiveFuelTargetSupplier() {
        return () -> currentBestEffectiveFuelTransform;
    }

    /** Returns the pose of the best-seen fuel piece across all cameras. */
    public Pose3d getBestFuelPose() {
        for (var currentInputs : inputs) {
            if (currentInputs.bestFuelPose != null && !currentInputs.bestFuelPose.equals(new Pose3d())) {
                return currentInputs.bestFuelPose;
            }
        }
        return null; // Or return new Pose3d() if null is not desired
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
        Pose3d bestPose = getBestFuelPose();
        if (bestPose != null) {
            Logger.recordOutput("FuelDetection/BestFuelPose", bestPose);
        }

        // --- Calculate and log the best effective fuel target ---
        Pose2d robotPose = RobotState.getDrive().getPose(); // Use the localization field here
        List<Pose3d> targets = getSeenFuelPoses();
        
        Pose3d bestTarget = null;
        double maxEffectiveness = -1.0;

        final double timeToAcquire = 1.0 / FuelDetectionConstants.INTAKE_SPEED_PIECES_PER_SECOND;

        for (Pose3d target : targets) {
            double distance = robotPose.getTranslation().getDistance(target.getTranslation().toTranslation2d());
            
            double timeToTravel = distance / FuelDetectionConstants.ROBOT_AVERAGE_SPEED_METERS_PER_SECOND;
            double totalTimeCost = timeToTravel + timeToAcquire;
            double effectiveness = 1.0 / totalTimeCost;

            if (effectiveness > maxEffectiveness) {
                maxEffectiveness = effectiveness;
                bestTarget = target;
            }
        }
        // Update the field and log
        currentBestEffectiveFuelTransform = (bestTarget != null) ? new Transform3d(new Pose3d(), bestTarget) : new Transform3d();
        Logger.recordOutput("FuelDetection/BestEffectiveFuelTransform", currentBestEffectiveFuelTransform);
    }
}
