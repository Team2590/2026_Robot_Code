package frc.robot.subsystems.objectdetection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.auto.GameObject;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class FuelDetection extends SubsystemBase {
    private final FuelDetectionIO io;
    private final FuelDetectionIOInputsAutoLogged inputs = new FuelDetectionIOInputsAutoLogged();

    public FuelDetection(FuelDetectionIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Vision/FuelDetection", inputs);
    }

    public List<GameObject> getFuelDetections() {
        List<GameObject> objects = new ArrayList<>();
        double now = Logger.getTimestamp(); // Approx current time

        for (int i = 0; i < inputs.totalFuelCount; i++) {
            if (i < inputs.fuelPoses.length) {
                Pose2d pose = inputs.fuelPoses[i];
                double confidence = (i < inputs.fuelConfidences.length)
                        ? inputs.fuelConfidences[i]
                        : 0.0;
                // Filter
                if (pose == null)
                    continue;

                objects.add(new GameObject(
                        GameObject.ObjectType.FUEL,
                        pose.getTranslation(),
                        confidence,
                        now));
            }
        }
        return objects;
    }
}
