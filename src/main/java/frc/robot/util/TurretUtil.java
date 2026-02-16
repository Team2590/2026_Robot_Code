package frc.robot.util;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;

public class TurretUtil {
    public static double getSafeTurretAngleDeg(
            double desiredFieldDeg,
            double currentTurretDeg) {

        double targetRobotRelative = desiredFieldDeg - RobotState.getDrive().getPose().getRotation().getDegrees();

        targetRobotRelative = wrapTo180(targetRobotRelative);

        double closest = getClosestEquivalent(targetRobotRelative, currentTurretDeg);

        double minAllowed = -SubsystemConstants.TurretConstants.TURRET_CLOCKWISE_LIMIT;
        double maxAllowed =  SubsystemConstants.TurretConstants.TURRET_COUNTER_CLOCKWISE_LIMIT;

        return clamp(closest, minAllowed, maxAllowed);
    }

    private static double wrapTo180(double degrees) {
        degrees %= 360.0;
        if (degrees >= 180.0) degrees -= 360.0;
        if (degrees < -180.0) degrees += 360.0;
        return degrees;
    }

    private static double getClosestEquivalent(double target, double current) {
        double currentWrapped = wrapTo180(current);
        double delta = wrapTo180(target - currentWrapped);
        double closest = current + delta;
        if (closest < -180) {
            return closest + 360;
        }
        return current + delta;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
