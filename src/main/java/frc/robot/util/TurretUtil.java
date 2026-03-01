package frc.robot.util;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;

public class TurretUtil {
    public static double getSafeTurretAngleDeg(
            double desiredFieldDeg,
            double currentTurretDeg) {

        double minAllowed = -SubsystemConstants.TurretConstants.TURRET_CLOCKWISE_LIMIT;
        double maxAllowed =  SubsystemConstants.TurretConstants.TURRET_COUNTER_CLOCKWISE_LIMIT;

        double targetRobotRelative = (desiredFieldDeg - RobotState.getDrive().getPose().getRotation().getDegrees() + 3600) % 360;

        double candidateA = targetRobotRelative;
        double candidateB = targetRobotRelative - 360;

        boolean aInRange = candidateA >= minAllowed && candidateA <= maxAllowed;
        boolean bInRange = candidateB >= minAllowed && candidateB <= maxAllowed;

        double chosen;
        if (aInRange && bInRange) {
            chosen = Math.abs(candidateA - currentTurretDeg) <= Math.abs(candidateB - currentTurretDeg)
                    ? candidateA : candidateB;
        } else if (aInRange) {
            chosen = candidateA;
        } else if (bInRange) {
            chosen = candidateB;
        } else {
            chosen = Math.abs(candidateA - currentTurretDeg) <= Math.abs(candidateB - currentTurretDeg)
                    ? candidateA : candidateB;
        }

        return clamp(chosen, minAllowed, maxAllowed);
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
