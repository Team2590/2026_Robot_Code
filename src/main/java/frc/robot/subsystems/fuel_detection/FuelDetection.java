package frc.robot.subsystems.fuel_detection;

import edu.wpi.first.math.geometry.Pose3d;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class FuelDetection extends SubsystemBase {
    private final FuelDetectionIO[] io;
    private final FuelDetectionIOInputsAutoLogged[] inputs;

    private final List<Pose3d> allSeenFuelPoses = new ArrayList<>();
    private final Set<Pose3d> uniquePoses = new HashSet<>(); // Reusable to avoid allocations

    public FuelDetection(FuelDetectionIO... fuelDetectionIOs) {
        this.io = new FuelDetectionIO[fuelDetectionIOs.length];
        this.inputs = new FuelDetectionIOInputsAutoLogged[io.length];
        int ioIndex = 0;

        // Add camera IOs to the array
        for (FuelDetectionIO cameraIO : fuelDetectionIOs) {
            this.io[ioIndex] = cameraIO;
            this.inputs[ioIndex] = new FuelDetectionIOInputsAutoLogged();
            ioIndex++;
        }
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
        uniquePoses.clear(); // Reuse instead of creating new HashSet

        for (int i = 0; i < io.length; i++) {
            io[i].updateInputs(inputs[i]);
            Logger.processInputs("FuelDetection/Camera" + i, inputs[i]);
            if (inputs[i].seenFuelPoses != null) {
                uniquePoses.addAll(Arrays.asList(inputs[i].seenFuelPoses));
            }
        }

        allSeenFuelPoses.addAll(uniquePoses);

        // Log aggregated data (only create array if there are poses)
        Logger.recordOutput("FuelDetection/TotalUniqueFuels", allSeenFuelPoses.size());
        if (!allSeenFuelPoses.isEmpty()) {
            Logger.recordOutput("FuelDetection/SeenFuelPoses", allSeenFuelPoses.toArray(new Pose3d[0]));
        }
        
        // For compatibility with old logging, log the best overall pose
        Pose3d bestPose = getBestFuelPose();
        if (bestPose != null) {
            Logger.recordOutput("FuelDetection/BestFuelPose", bestPose);
        }
    }
}
