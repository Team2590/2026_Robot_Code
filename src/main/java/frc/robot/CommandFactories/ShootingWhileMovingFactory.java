package frc.robot.CommandFactories;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class ShootingWhileMovingFactory {
    public static Command shootingWhileMoving(double turretAngle, double hoodAngle, double flywheelTopspinRPM,
            double flywheelBackspinRPM) {
        return Commands.parallel(TurretFactory.setPosition(turretAngle), HoodFactory.setPosition(hoodAngle),
                FlywheelFactory.runRpmTopspin(flywheelTopspinRPM), FlywheelFactory.runRpmBackspin(flywheelBackspinRPM));
    }
}
