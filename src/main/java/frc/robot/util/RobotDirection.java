package frc.robot.util;

import frc.robot.RobotState;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

public class RobotDirection {
    public static enum Directions {
        FRONT,
        BACK
    }

    private static final double MIN_SPEED_MPS = 0.2;
    private static Directions lastDirection = Directions.FRONT;

    public static Directions getDirection() {
        ChassisSpeeds chassisSpeeds = RobotState.getDrive().getChassisSpeeds();
        double vx = chassisSpeeds.vxMetersPerSecond;

        if (vx > MIN_SPEED_MPS) {
            lastDirection = Directions.FRONT;
        } else if (vx < -MIN_SPEED_MPS) {
            lastDirection = Directions.BACK;
        }

        return lastDirection;
    }
}