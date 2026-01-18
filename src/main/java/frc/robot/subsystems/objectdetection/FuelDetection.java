package frc.robot.subsystems.objectdetection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.auto.GameObject;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;

public class FuelDetection extends SubsystemBase {
    private final FuelDetectionIO io;
    private final FuelDetectionIOInputsAutoLogged inputs = new FuelDetectionIOInputsAutoLogged();

    public FuelDetection(FuelDetectionIO io) {
        this.io = io;
    }

    private final List<GameObject> persistentObjects = new ArrayList<>();
    private static final double DETECTION_MAX_AGE = 1.5; // Seconds

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Vision/FuelDetection", inputs);

        updatePersistentObjects();
    }

    private void updatePersistentObjects() {
        double now = Logger.getTimestamp();

        List<GameObject> newDetections = new ArrayList<>();
        for (int i = 0; i < inputs.totalFuelCount; i++) {
            if (i < inputs.fuelPoses.length && inputs.fuelPoses[i] != null) {
                double confidence = (i < inputs.fuelConfidences.length) ? inputs.fuelConfidences[i] : 0.0;
                newDetections.add(new GameObject(
                        GameObject.ObjectType.FUEL,
                        inputs.fuelPoses[i].getTranslation(),
                        confidence,
                        now));
            }
        }

        for (GameObject newObject : newDetections) {
            boolean matched = false;
            for (int i = 0; i < persistentObjects.size(); i++) {
                GameObject existingObject = persistentObjects.get(i);
                if (existingObject.position().getDistance(newObject.position()) < 0.5) {
                    persistentObjects.set(i, newObject);
                    matched = true;
                    break;
                }
            }
            if (!matched) {
                persistentObjects.add(newObject);
            }
        }

        persistentObjects.removeIf(gameObject -> (now - gameObject.timestamp()) > DETECTION_MAX_AGE);

        List<Pose2d> objectPoses = new ArrayList<>();
        for (GameObject gameObject : persistentObjects) {
            objectPoses.add(new Pose2d(gameObject.position(), new edu.wpi.first.math.geometry.Rotation2d()));
        }
        Logger.recordOutput("Vision/FuelDetection/PersistentObjects", objectPoses.toArray(new Pose2d[0]));
    }

    public List<GameObject> getFuelDetections() {
        return new ArrayList<>(persistentObjects);
    }
}
