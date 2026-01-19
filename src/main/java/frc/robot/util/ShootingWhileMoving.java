package frc.robot.util;

import org.littletonrobotics.junction.AutoLog;

public class ShootingWhileMoving {
    @AutoLog
    public static class ShootingWhileMovingOutputs {
        public double hoodAngle;
        public double topspinFlywheelRPM;
        public double backspinFlywheelRPM;
        public double turretAngle;
    }

    public static void updateInputs(ShootingWhileMovingOutputs inputs) {
        // logic. prahas lock in (supposed to be the prayer emoji, but it broke the build)
        // the inputs will be RobotState.getDrive.getPose() etc. I don't think we need to save them here
    }
}
