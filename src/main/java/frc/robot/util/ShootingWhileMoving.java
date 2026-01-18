package frc.robot.util;

import org.littletonrobotics.junction.AutoLog;

public class ShootingWhileMoving {
    @AutoLog
    public static class ShootingWhileMovingInputs {
        public double hoodAngle;
        public double topspinFlywheelRPM;
        public double backspinFlywheelRPM;
        public double turretAngle;
    }

    public static void updateInputs(ShootingWhileMovingInputs inputs) {
        // logic. prahas lock in (supposed to be the prayer emoji, but it broke the build)
    }
}
