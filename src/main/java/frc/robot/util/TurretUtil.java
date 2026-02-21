package frc.robot.util;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;

public class TurretUtil {
    public static double getSafeTurretAngleDeg(
            double desiredFieldDeg,
            double currentTurretDeg) {

        double targetRobotRelative = (desiredFieldDeg - RobotState.getDrive().getPose().getRotation().getDegrees() + 3600) % 360;

        if (targetRobotRelative <= 180) {
            return targetRobotRelative;
        }

        double minAllowed = -SubsystemConstants.TurretConstants.TURRET_CLOCKWISE_LIMIT;
        double maxAllowed =  SubsystemConstants.TurretConstants.TURRET_COUNTER_CLOCKWISE_LIMIT;

        double deltaA = Math.abs(targetRobotRelative - currentTurretDeg);
        double deltaB = Math.abs(targetRobotRelative - currentTurretDeg - 360);

        double closest;
        double chosen;
        if (deltaA < deltaB) {
            closest = targetRobotRelative;
        } else {
            closest = targetRobotRelative - 360;
        }

        if (Math.min(deltaA, deltaB) <= SubsystemConstants.TurretConstants.CLOSE_THRESHOLD) {
            chosen = closest;
        } else if (Math.abs(targetRobotRelative) <= 270) {
            chosen = targetRobotRelative;
        } else {
            chosen = targetRobotRelative - 360;
        }

        return chosen;

    }

    private static double wrapTo180(double degrees) {
        degrees %= 360.0;
        if (degrees >= 180.0) degrees -= 360.0;
        if (degrees < -180.0) degrees += 360.0;
        return degrees;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
