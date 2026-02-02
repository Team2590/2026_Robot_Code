package frc.robot.util;

import frc.robot.RobotState;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

public class RobotDirection {
    public static enum Directions {
        LEFT,
        RIGHT
    }

    private static final double MIN_SPEED_MPS = 0.2;
    private static Directions lastDirection = Directions.LEFT;

    public static Directions getDirection() {
        ChassisSpeeds chassisSpeeds = RobotState.getDrive().getChassisSpeeds();
        double vy = chassisSpeeds.vyMetersPerSecond;

        if (vy > MIN_SPEED_MPS) {
            lastDirection = Directions.LEFT;
        } else if (vy < -MIN_SPEED_MPS) {
            lastDirection = Directions.RIGHT;
        }

        return lastDirection;
    }
}