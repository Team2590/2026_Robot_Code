package frc.robot.auto;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;

public class WorldModel {

    private final Supplier<Pose2d> poseSupplier;
    private final List<GameObject> detectedObjects = new ArrayList<>();
    private Pose2d currentPose = null;
    private volatile boolean hasGamePiece = false;
    private double lastUpdateTimestamp = 0.0;
    private static final double DETECTION_MAX_AGE = 1.0;
    private final Supplier<List<GameObject>> detectionSupplier;

    public WorldModel(Supplier<Pose2d> poseSupplier, Supplier<List<GameObject>> detectionSupplier) {
        this.poseSupplier = poseSupplier;
        this.detectionSupplier = detectionSupplier;
    }

    public WorldModel(Supplier<Pose2d> poseSupplier) {
        this(poseSupplier, null);
    }

    public Optional<Pose2d> getRobotPose() {
        return Optional.ofNullable(currentPose);
    }

    public List<GameObject> getDetectedObjects() {
        return new ArrayList<>(detectedObjects);
    }

    public List<GameObject> getDetectedObjectsByType(GameObject.ObjectType type) {
        List<GameObject> filtered = new ArrayList<>();
        for (GameObject obj : detectedObjects) {
            if (obj.type() == type) {
                filtered.add(obj);
            }
        }
        return filtered;
    }

    public Optional<GameObject> getNearestObject(GameObject.ObjectType type) {
        if (currentPose == null) {
            return Optional.empty();
        }
        Translation2d robotPos = currentPose.getTranslation();
        return getDetectedObjectsByType(type).stream()
                .min(Comparator.comparingDouble(obj -> obj.getDistanceFrom(robotPos)));
    }

    public boolean hasGamePiece() {
        return hasGamePiece;
    }

    public void setHasGamePiece(boolean hasPiece) {
        this.hasGamePiece = hasPiece;
    }

    public double getTimestamp() {
        return lastUpdateTimestamp;
    }

    public void update() {
        lastUpdateTimestamp = Timer.getFPGATimestamp();
        Pose2d pose = poseSupplier.get();
        if (pose != null) {
            currentPose = pose; // Update currentPose as it's used by getRobotPose()
            // Assuming updateRobotPose would update currentPose or currentRobotPose
            // For now, just updating currentPose to maintain existing functionality
        }

        if (detectionSupplier != null) {
            List<GameObject> newObjects = detectionSupplier.get();
            if (newObjects != null) {
                for (GameObject obj : newObjects) {
                    addDetection(obj);
                }
            }
        }
        detectedObjects.removeIf(obj -> !obj.isFresh(lastUpdateTimestamp, DETECTION_MAX_AGE));

        // Log detected objects
        List<Pose2d> objectPoses = new ArrayList<>();
        for (GameObject obj : detectedObjects) {
            objectPoses.add(new Pose2d(obj.position(), new edu.wpi.first.math.geometry.Rotation2d()));
        }
        org.littletonrobotics.junction.Logger.recordOutput(
                "WorldModel/DetectedObjects", objectPoses.toArray(new Pose2d[0]));
    }

    public boolean isLocalizationAvailable() {
        return getRobotPose().isPresent();
    }

    public double getDistanceTo(Pose2d target) {
        return getRobotPose()
                .map(pose -> pose.getTranslation().getDistance(target.getTranslation()))
                .orElse(Double.MAX_VALUE);
    }

    public void addDetection(GameObject detection) {
        for (int i = 0; i < detectedObjects.size(); i++) {
            GameObject existing = detectedObjects.get(i);
            if (existing.type() == detection.type() &&
                    existing.position().getDistance(detection.position()) < 0.5) {
                detectedObjects.set(i, detection);
                return;
            }
        }
        detectedObjects.add(detection);
    }
}
