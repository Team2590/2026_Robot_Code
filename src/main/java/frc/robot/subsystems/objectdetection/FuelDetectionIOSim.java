package frc.robot.subsystems.objectdetection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.ArrayList;
import java.util.List;

public class FuelDetectionIOSim implements FuelDetectionIO {
    private static final List<Pose2d> simulatedFuel = new ArrayList<>();

    public FuelDetectionIOSim() {
        // Default: Fake fuel cluster near X=3.0, Y=6.0
        addFuel(new Pose2d(3.0, 6.0, new Rotation2d()));
        addFuel(new Pose2d(3.5, 6.2, new Rotation2d()));
        addFuel(new Pose2d(2.8, 5.8, new Rotation2d()));
    }

    public static void addFuel(Pose2d pose) {
        simulatedFuel.add(pose);
    }

    public static void clearFuel() {
        simulatedFuel.clear();
    }

    @Override
    public void updateInputs(FuelDetectionIOInputs inputs) {
        inputs.fuelPoses = simulatedFuel.toArray(new Pose2d[0]);

        // Auto-generate high confidence
        inputs.fuelConfidences = new double[simulatedFuel.size()];
        for (int i = 0; i < simulatedFuel.size(); i++) {
            inputs.fuelConfidences[i] = 1.0;
        }

        inputs.totalFuelCount = simulatedFuel.size();
    }
}
