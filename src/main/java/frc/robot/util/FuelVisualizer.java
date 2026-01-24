package frc.robot.util;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicInteger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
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
  
  // Fuel velocity tracking
  private static final Map<Integer, Translation3d> fuelVelocities = new ConcurrentHashMap<>();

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
              
              fuelVelocities.put(id, new Translation3d(initialVx, initialVy, initialVz));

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
                    fuelVelocities.put(id, new Translation3d(velocity[0], velocity[1], velocity[2]));

                    if (hitGround || timer.get() > 5.0) {
                      timer.stop();
                    }
                  })
                  .until(() -> !timer.isRunning())
                  .finallyDo(
                      () -> {
                        RobotState.getFuelPoses().remove(id);
                        fuelVelocities.remove(id);
                      });
            },
            Set.of())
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
  
  public static void updateCollisions() {
    Pose2d robotPose = RobotState.getDrive().getPose();
    ChassisSpeeds speeds = RobotState.getDrive().getChassisSpeeds();
    Translation2d robotVel = new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    
    List<Integer> toRemove = new ArrayList<>();
    
    for (Map.Entry<Integer, Pose3d> entry : RobotState.getFuelPoses().entrySet()) {
      int id = entry.getKey();
      Pose3d fuelPose = entry.getValue();
      Translation3d fuelVel = fuelVelocities.getOrDefault(id, new Translation3d());
      
      // Check if fuel should be intaked first (left or right side)
      if (shouldIntakeFuel(fuelPose, robotPose)) {
        toRemove.add(id);
        Commands.waitSeconds(0.2).andThen(shoot()).schedule();
      } else {
        handleRobotCollision(id, fuelPose, fuelVel, robotPose, robotVel);
      }
      
      handleFieldBoundaries(id, fuelPose, fuelVel);
    }
    
    for (int id : toRemove) {
      RobotState.getFuelPoses().remove(id);
      fuelVelocities.remove(id);
    }
  }
  
  private static void handleRobotCollision(int id, Pose3d fuelPose, Translation3d fuelVel, 
                                          Pose2d robotPose, Translation2d robotVel) {
    if (fuelPose.getZ() > FuelConstants.BUMPER_HEIGHT) return;
    
    Translation2d relativePos = new Pose2d(fuelPose.getTranslation().toTranslation2d(), Rotation2d.kZero)
        .relativeTo(robotPose)
        .getTranslation();
    
    double distanceToBottom = -FuelConstants.FUEL_RADIUS - FuelConstants.ROBOT_LENGTH / 2 - relativePos.getX();
    double distanceToTop = -FuelConstants.FUEL_RADIUS - FuelConstants.ROBOT_LENGTH / 2 + relativePos.getX();
    double distanceToRight = -FuelConstants.FUEL_RADIUS - FuelConstants.ROBOT_WIDTH / 2 - relativePos.getY();
    double distanceToLeft = -FuelConstants.FUEL_RADIUS - FuelConstants.ROBOT_WIDTH / 2 + relativePos.getY();
    
    if (distanceToBottom > 0 || distanceToTop > 0 || distanceToRight > 0 || distanceToLeft > 0) {
      return;
    }
    
    Translation2d posOffset;
    if (distanceToBottom >= distanceToTop && distanceToBottom >= distanceToRight && distanceToBottom >= distanceToLeft) {
      posOffset = new Translation2d(distanceToBottom, 0);
    } else if (distanceToTop >= distanceToBottom && distanceToTop >= distanceToRight && distanceToTop >= distanceToLeft) {
      posOffset = new Translation2d(-distanceToTop, 0);
    } else if (distanceToRight >= distanceToBottom && distanceToRight >= distanceToTop && distanceToRight >= distanceToLeft) {
      posOffset = new Translation2d(0, distanceToRight);
    } else {
      posOffset = new Translation2d(0, -distanceToLeft);
    }
    
    posOffset = posOffset.rotateBy(robotPose.getRotation());
    Translation3d newPos = fuelPose.getTranslation().plus(new Translation3d(posOffset));
    Translation2d normal = posOffset.div(posOffset.getNorm());
    
    Translation3d newVel = fuelVel;
    if (fuelVel.toTranslation2d().dot(normal) < 0) {
      newVel = newVel.plus(new Translation3d(normal.times(-fuelVel.toTranslation2d().dot(normal) * (1 + FuelConstants.ROBOT_COR))));
    }
    if (robotVel.dot(normal) > 0) {
      newVel = newVel.plus(new Translation3d(normal.times(robotVel.dot(normal))));
    }
    
    RobotState.getFuelPoses().put(id, new Pose3d(newPos, fuelPose.getRotation()));
    fuelVelocities.put(id, newVel);
  }
  
  private static void handleFieldBoundaries(int id, Pose3d fuelPose, Translation3d fuelVel) {
    Translation3d pos = fuelPose.getTranslation();
    Translation3d vel = fuelVel;
    boolean updated = false;
    
    if (pos.getX() < FuelConstants.FUEL_RADIUS && vel.getX() < 0) {
      pos = pos.plus(new Translation3d(FuelConstants.FUEL_RADIUS - pos.getX(), 0, 0));
      vel = vel.plus(new Translation3d(-(1 + FuelConstants.FIELD_COR) * vel.getX(), 0, 0));
      updated = true;
    } else if (pos.getX() > FuelConstants.FIELD_LENGTH - FuelConstants.FUEL_RADIUS && vel.getX() > 0) {
      pos = pos.plus(new Translation3d(FuelConstants.FIELD_LENGTH - FuelConstants.FUEL_RADIUS - pos.getX(), 0, 0));
      vel = vel.plus(new Translation3d(-(1 + FuelConstants.FIELD_COR) * vel.getX(), 0, 0));
      updated = true;
    }
    
    if (pos.getY() < FuelConstants.FUEL_RADIUS && vel.getY() < 0) {
      pos = pos.plus(new Translation3d(0, FuelConstants.FUEL_RADIUS - pos.getY(), 0));
      vel = vel.plus(new Translation3d(0, -(1 + FuelConstants.FIELD_COR) * vel.getY(), 0));
      updated = true;
    } else if (pos.getY() > FuelConstants.FIELD_WIDTH - FuelConstants.FUEL_RADIUS && vel.getY() > 0) {
      pos = pos.plus(new Translation3d(0, FuelConstants.FIELD_WIDTH - FuelConstants.FUEL_RADIUS - pos.getY(), 0));
      vel = vel.plus(new Translation3d(0, -(1 + FuelConstants.FIELD_COR) * vel.getY(), 0));
      updated = true;
    }
    
    if (updated) {
      RobotState.getFuelPoses().put(id, new Pose3d(pos, fuelPose.getRotation()));
      fuelVelocities.put(id, vel);
    }
  }
  
  private static boolean shouldIntakeFuel(Pose3d fuelPose, Pose2d robotPose) {
    if (fuelPose.getZ() > FuelConstants.BUMPER_HEIGHT) return false;
    
    Translation2d relativePos = new Pose2d(fuelPose.getTranslation().toTranslation2d(), Rotation2d.kZero)
        .relativeTo(robotPose)
        .getTranslation();
    
    if (relativePos.getX() >= FuelConstants.INTAKE_X_MIN_LEFT && relativePos.getX() <= FuelConstants.INTAKE_X_MAX_LEFT &&
        relativePos.getY() >= FuelConstants.INTAKE_Y_MIN_LEFT && relativePos.getY() <= FuelConstants.INTAKE_Y_MAX_LEFT) {
      return true;
    }
    
    if (relativePos.getX() >= FuelConstants.INTAKE_X_MIN_RIGHT && relativePos.getX() <= FuelConstants.INTAKE_X_MAX_RIGHT &&
        relativePos.getY() >= FuelConstants.INTAKE_Y_MIN_RIGHT && relativePos.getY() <= FuelConstants.INTAKE_Y_MAX_RIGHT) {
      return true;
    }
    
    return false;
  }
  
  public static void spawnStartingFuel() {
    RobotState.getFuelPoses().clear();
    fuelVelocities.clear();
    
    Translation3d center = new Translation3d(FuelConstants.FIELD_LENGTH / 2, FuelConstants.FIELD_WIDTH / 2, FuelConstants.FUEL_RADIUS);
    for (int i = 0; i < 15; i++) {
      for (int j = 0; j < 6; j++) {
        spawnFuel(center.plus(new Translation3d(0.076 + 0.152 * j, 0.0254 + 0.076 + 0.152 * i, 0)));
        spawnFuel(center.plus(new Translation3d(-0.076 - 0.152 * j, 0.0254 + 0.076 + 0.152 * i, 0)));
        spawnFuel(center.plus(new Translation3d(0.076 + 0.152 * j, -0.0254 - 0.076 - 0.152 * i, 0)));
        spawnFuel(center.plus(new Translation3d(-0.076 - 0.152 * j, -0.0254 - 0.076 - 0.152 * i, 0)));
      }
    }

    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 4; j++) {
        spawnFuel(new Translation3d(0.076 + 0.152 * j, 5.95 + 0.076 + 0.152 * i, FuelConstants.FUEL_RADIUS));
        spawnFuel(new Translation3d(0.076 + 0.152 * j, 5.95 - 0.076 - 0.152 * i, FuelConstants.FUEL_RADIUS));
        spawnFuel(new Translation3d(FuelConstants.FIELD_LENGTH - 0.076 - 0.152 * j, 2.09 + 0.076 + 0.152 * i, FuelConstants.FUEL_RADIUS));
        spawnFuel(new Translation3d(FuelConstants.FIELD_LENGTH - 0.076 - 0.152 * j, 2.09 - 0.076 - 0.152 * i, FuelConstants.FUEL_RADIUS));
      }
    }
  }
  
  private static void spawnFuel(Translation3d position) {
    int id = NEXT_FUEL_ID.getAndIncrement();
    RobotState.getFuelPoses().put(id, new Pose3d(position, new Rotation3d()));
    fuelVelocities.put(id, new Translation3d());
  }
}