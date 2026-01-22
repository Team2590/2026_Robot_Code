package frc.robot.util;

import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ScheduleCommand;
import frc.robot.Constants;
import frc.robot.RobotState;

public class FuelVisualizer {
  private static final Transform3d launcherTransform = new Transform3d(
      FuelConstants.LAUNCHER_X_OFFSET,
      FuelConstants.LAUNCHER_Y_OFFSET,
      FuelConstants.LAUNCHER_Z_OFFSET,
      new Rotation3d());
  private static final AtomicInteger NEXT_FUEL_ID = new AtomicInteger();

  public static Command shoot() {
    return new ScheduleCommand(
        Commands.defer(
            () -> {
              final Rotation3d launcherRotation = new Rotation3d(
                  Units.degreesToRadians(RobotState.getHood().getPositionDegrees()), 0,
                  Units.degreesToRadians(RobotState.getTurret().getPositionDegrees()));
              final Pose3d startPose = new Pose3d(RobotState.getDrive().getPose())
                  .transformBy(launcherTransform.plus(new Transform3d(new Translation3d(), launcherRotation)));
              final double robotYaw = RobotState.getDrive().getPose().getRotation().getRadians();
              final double launchAngle = Units.degreesToRadians(RobotState.getHood().getPositionDegrees());
              final double flywheelRPM = RobotState.getFlywheel().getRPM();
              final double shotSpeed = flywheelRPM * Math.PI * FuelConstants.FLYWHEEL_DIAMETER
                  * FuelConstants.FLYWHEEL_EFFICIENCY / 60.0;
              final double horizontalSpeed = shotSpeed * Math.cos(launchAngle);
              final double initialVx = horizontalSpeed * Math.cos(robotYaw);
              final double initialVy = horizontalSpeed * Math.sin(robotYaw);
              final double initialVz = shotSpeed * Math.sin(launchAngle);

              int id = NEXT_FUEL_ID.getAndIncrement();
              RobotState.getFuelPoses().put(id, startPose);

              final Timer timer = new Timer();
              timer.start();

              final double[] position = new double[] {
                  startPose.getX(), startPose.getY(), startPose.getZ()
              };
              final double[] velocity = new double[] { initialVx, initialVy, initialVz };
              final double[] spinRate = new double[] { FuelConstants.INITIAL_SPIN_RATE };

              return Commands.run(
                  () -> {
                    double speed = Math.sqrt(
                        velocity[0] * velocity[0]
                            + velocity[1] * velocity[1]
                            + velocity[2] * velocity[2]);

                    double reynoldsNumber = (speed * FuelConstants.FUEL_DIAMETER) / FuelConstants.KINEMATIC_VISCOSITY;
                    double dragCoefficient;
                    if (reynoldsNumber < 1.0) {
                      dragCoefficient = 24.0 / reynoldsNumber;
                    } else if (reynoldsNumber < 1000.0) {
                      dragCoefficient = 24.0 / reynoldsNumber * (1.0 + 0.15 * Math.pow(reynoldsNumber, 0.687));
                    } else if (reynoldsNumber < 200000.0) {
                      dragCoefficient = 0.47;
                    } else {
                      dragCoefficient = 0.2;
                    }

                    double spinParameter = (spinRate[0] * FuelConstants.FUEL_RADIUS) / speed;
                    double liftCoefficient = FuelConstants.MAGNUS_CONSTANT * spinParameter;

                    double dragMagnitude = 0.5
                        * FuelConstants.AIR_DENSITY
                        * dragCoefficient
                        * FuelConstants.CROSS_SECTIONAL_AREA
                        * speed
                        * speed;
                    double dragAccelX = -(dragMagnitude / FuelConstants.FUEL_MASS) * (velocity[0] / speed);
                    double dragAccelY = -(dragMagnitude / FuelConstants.FUEL_MASS) * (velocity[1] / speed);
                    double dragAccelZ = -(dragMagnitude / FuelConstants.FUEL_MASS) * (velocity[2] / speed);

                    double xySpeed = Math.sqrt(velocity[0] * velocity[0] + velocity[1] * velocity[1]);
                    double liftMagnitude = 0.5
                        * FuelConstants.AIR_DENSITY
                        * liftCoefficient
                        * FuelConstants.CROSS_SECTIONAL_AREA
                        * xySpeed
                        * xySpeed;
                    double liftAccelZ = liftMagnitude / FuelConstants.FUEL_MASS;

                    double spinDecayRate = FuelConstants.SPIN_DECAY_COEFFICIENT * spinRate[0] * spinRate[0];

                    velocity[0] += dragAccelX * Constants.SIM_UPDATE_PERIOD;
                    velocity[1] += dragAccelY * Constants.SIM_UPDATE_PERIOD;
                    velocity[2] += (dragAccelZ + liftAccelZ - FuelConstants.GRAVITY) * Constants.SIM_UPDATE_PERIOD;

                    spinRate[0] -= spinDecayRate * Constants.SIM_UPDATE_PERIOD;
                    spinRate[0] = Math.max(0, spinRate[0]);

                    position[0] += velocity[0] * Constants.SIM_UPDATE_PERIOD;
                    position[1] += velocity[1] * Constants.SIM_UPDATE_PERIOD;
                    position[2] += velocity[2] * Constants.SIM_UPDATE_PERIOD;

                    double blueHubX = FuelConstants.HUB_DISTANCE_FROM_WALL;
                    double blueHubY = FuelConstants.FIELD_WIDTH / 2.0;
                    double redHubX = FuelConstants.FIELD_LENGTH - FuelConstants.HUB_DISTANCE_FROM_WALL;
                    double redHubY = blueHubY;

                    checkHubCollision(position, velocity, blueHubX, blueHubY, FuelConstants.FUEL_RADIUS);
                    checkHubCollision(position, velocity, redHubX, redHubY, FuelConstants.FUEL_RADIUS);

                    boolean hitGround = position[2] <= 0;

                    Pose3d currentPose = new Pose3d(
                        position[0],
                        position[1],
                        Math.max(0, position[2]),
                        startPose.getRotation());

                    RobotState.getFuelPoses().put(id, currentPose);

                    if (hitGround || timer.get() > 5.0) {
                      timer.stop();
                    }
                  })
                  .until(() -> !timer.isRunning())
                  .finallyDo(
                      () -> {
                        RobotState.getFuelPoses().remove(id);
                      });
            },
            Set.of(RobotState.getDrive(), RobotState.getFlywheel(), RobotState.getTurret(), RobotState.getHood()))
            .ignoringDisable(true));
  }

  private static void checkHubCollision(double[] position, double[] velocity, double hubX, double hubY,
      double fuelRadius) {
    double halfSize = FuelConstants.HUB_SIZE / 2.0;
    double halfOpening = FuelConstants.HUB_OPENING_SIZE / 2.0;

    if (position[2] >= FuelConstants.HUB_OPENING_HEIGHT - fuelRadius
        && position[2] <= FuelConstants.HUB_OPENING_HEIGHT + fuelRadius) {
      double dx = position[0] - hubX;
      double dy = position[1] - hubY;

      if (Math.abs(dx) < halfSize + fuelRadius && Math.abs(dy) < halfSize + fuelRadius) {
        double distFromCenter = Math.sqrt(dx * dx + dy * dy);

        if (distFromCenter < halfOpening) {
          return;
        }

        double edgeDistX = Math.abs(dx) - halfSize;
        double edgeDistY = Math.abs(dy) - halfSize;

        if (edgeDistX > edgeDistY) {
          velocity[0] = -velocity[0] * FuelConstants.RESTITUTION_COEFFICIENT;
          position[0] = hubX + Math.signum(dx) * (halfSize + fuelRadius);
        } else {
          velocity[1] = -velocity[1] * FuelConstants.RESTITUTION_COEFFICIENT;
          position[1] = hubY + Math.signum(dy) * (halfSize + fuelRadius);
        }
      }
    }
  }
}
