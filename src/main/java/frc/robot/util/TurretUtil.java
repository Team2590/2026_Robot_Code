package frc.robot.util;

import frc.robot.SubsystemConstants;
import frc.robot.subsystems.localization.Localization;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.RobotState;

public class TurretUtil {
    private static final double VELOCITY_FF_RAMP_ERROR_DEG = 0.25;

    public static double getSafeTurretAngleDeg(
            double desiredFieldDeg,
            double currentTurretDeg) {

        Pose2d estimatedPose = Localization.getEstimatedPose();
        double targetRobotRelative = (desiredFieldDeg - estimatedPose.getRotation().getDegrees() + 3600) % 360;

        double minAllowed = -SubsystemConstants.TurretConstants.TURRET_CLOCKWISE_LIMIT;
        double maxAllowed = SubsystemConstants.TurretConstants.TURRET_COUNTER_CLOCKWISE_LIMIT;

        double candidateUp = targetRobotRelative;
        double candidateDown = targetRobotRelative - 360;

        boolean upInRange = candidateUp >= minAllowed && candidateUp <= maxAllowed;
        boolean downInRange = candidateDown >= minAllowed && candidateDown <= maxAllowed;

        // If only one representation is inside the physical range, always use it.
        if (upInRange && !downInRange) {
            return candidateUp;
        }
        if (!upInRange && downInRange) {
            return candidateDown;
        }

        double deltaA = Math.abs(candidateUp - currentTurretDeg);
        double deltaB = Math.abs(candidateDown - currentTurretDeg);

        double closest;
        double chosen;
        if (deltaA < deltaB) {
            closest = candidateUp;
        } else {
            closest = candidateDown;
        }

        double overlapMidpointDeg = (minAllowed + maxAllowed) / 2.0;
        if (Math.min(deltaA, deltaB) <= SubsystemConstants.TurretConstants.CLOSE_THRESHOLD) {
            chosen = closest;
        } else if (targetRobotRelative <= overlapMidpointDeg) {
            chosen = candidateUp;
        } else {
            chosen = candidateDown;
        }

        return chosen;

    }

    public static double clampVelocityFeedforward(
            double currentTurretDeg, double velocityDegreesPerSec, double errorDegrees) {

        double minAllowed = -SubsystemConstants.TurretConstants.TURRET_CLOCKWISE_LIMIT;
        double maxAllowed = SubsystemConstants.TurretConstants.TURRET_COUNTER_CLOCKWISE_LIMIT;
        double margin = SubsystemConstants.TurretConstants.VELOCITY_FF_NEAR_LIMIT_DEG;

        boolean movingAwayFromTarget = velocityDegreesPerSec * errorDegrees > 0.0; // Error and velocity have same signs
        boolean nearLimits = currentTurretDeg >= maxAllowed - margin || currentTurretDeg <= minAllowed + margin;

        if (!movingAwayFromTarget || nearLimits) {
            return 0.0;
        }

        // Scale down target velocity as the error decreases
        double errorMagDeg = Math.abs(errorDegrees);
        double rampScale = Math.min(1.0, errorMagDeg / VELOCITY_FF_RAMP_ERROR_DEG);
        return velocityDegreesPerSec * rampScale;
    }

    private static double wrapTo180(double degrees) {
        degrees %= 360.0;
        if (degrees >= 180.0)
            degrees -= 360.0;
        if (degrees < -180.0)
            degrees += 360.0;
        return degrees;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
