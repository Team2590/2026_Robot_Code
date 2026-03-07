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
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.GamepieceSimConstants;
import frc.robot.PhysicalConstants;
import frc.robot.FieldConstants;

public class FuelVisualizer {
  private static final Transform3d launcherTransform = new Transform3d(
      GamepieceSimConstants.LAUNCHER_X_OFFSET,
      GamepieceSimConstants.LAUNCHER_Y_OFFSET,
      0.0,
      new Rotation3d());
  private static final AtomicInteger NEXT_FUEL_ID = new AtomicInteger();

  private static final Map<Integer, Translation3d> fuelVelocities = new ConcurrentHashMap<>();

  private static final Set<Integer> collidingFuel = ConcurrentHashMap.newKeySet();

  public static Command shoot() {
    return new ScheduleCommand(
        Commands.defer(
            () -> {
              final double hoodDegrees = RobotState.getHood().getPositionDegrees();
              final Rotation3d launcherRotation = new Rotation3d(
                  Units.degreesToRadians(hoodDegrees), 0,
                  Units.degreesToRadians(RobotState.getTurret().getPositionDegreesRobotRelative()));
              final double launcherZOffset = Units.inchesToMeters(
                  18.5 + 4.7 * Math.sin(Units.degreesToRadians(hoodDegrees)));
              final Pose3d startPose = new Pose3d(RobotState.getDrive().getPose())
                  .transformBy(launcherTransform
                      .plus(new Transform3d(new Translation3d(0.0, 0.0, launcherZOffset), new Rotation3d()))
                      .plus(new Transform3d(new Translation3d(), launcherRotation)));
              final double robotYaw = RobotState.getDrive().getPose().getRotation().getRadians();
              final double turretAngle = Units.degreesToRadians(RobotState.getTurret().getPositionDegreesRobotRelative());
              final double totalYaw = robotYaw + turretAngle;
              final double launchAngle = Units.degreesToRadians(90.0 - RobotState.getHood().getPositionDegrees());
              final double flywheelRPM = RobotState.getFlywheel().getRPM();

              double rpmToRads = 2 * Math.PI / 60.0;
              double vPerRpmBack = (4.0 * 0.0254 / 2.0) * rpmToRads; // 4 inches to meters
              double vPerRpmTop = (1.0 * 0.0254 / 2.0) * rpmToRads; // 1 inch to meters
              double vFactor = (vPerRpmBack + vPerRpmTop) / 2.0;

              final double shotSpeed = flywheelRPM * vFactor;
              final double horizontalSpeed = shotSpeed * Math.cos(launchAngle);

              final double shooterVx = horizontalSpeed * Math.cos(totalYaw);
              final double shooterVy = horizontalSpeed * Math.sin(totalYaw);
              final double shooterVz = shotSpeed * Math.sin(launchAngle);

              ChassisSpeeds robotSpeeds = RobotState.getDrive().getChassisSpeeds();
              double omega = robotSpeeds.omegaRadiansPerSecond;

              double shotOffsetX = GamepieceSimConstants.LAUNCHER_X_OFFSET;
              double shotOffsetY = GamepieceSimConstants.LAUNCHER_Y_OFFSET;
              double tanVelX_robot = shotOffsetY * omega;
              double tanVelY_robot = -shotOffsetX * omega;
              double tanVx = tanVelX_robot * Math.cos(robotYaw) - tanVelY_robot * Math.sin(robotYaw);
              double tanVy = tanVelX_robot * Math.sin(robotYaw) + tanVelY_robot * Math.cos(robotYaw);

              double robotVx = robotSpeeds.vxMetersPerSecond * Math.cos(robotYaw)
                  - robotSpeeds.vyMetersPerSecond * Math.sin(robotYaw);
              double robotVy = robotSpeeds.vxMetersPerSecond * Math.sin(robotYaw)
                  + robotSpeeds.vyMetersPerSecond * Math.cos(robotYaw);
              final double initialVx = shooterVx + robotVx + tanVx;
              final double initialVy = shooterVy + robotVy + tanVy;
              final double initialVz = shooterVz;

              int id = NEXT_FUEL_ID.getAndIncrement();
              RobotState.getFuelPoses().put(id, startPose);

              final Timer timer = new Timer();
              timer.start();

              final double[] position = new double[] {
                  startPose.getX(), startPose.getY(), startPose.getZ()
              };
              final double[] velocity = new double[] { initialVx, initialVy, initialVz };
              final double[] spinRate = new double[] { GamepieceSimConstants.INITIAL_SPIN_RATE };

              fuelVelocities.put(id, new Translation3d(initialVx, initialVy, initialVz));

              return Commands.run(
                  () -> {
                    double speed = Math.sqrt(
                        velocity[0] * velocity[0]
                            + velocity[1] * velocity[1]
                            + velocity[2] * velocity[2]);

                    // Used fixed drag coefficient to match shot_table.json
                    double dragCoefficient = 0.47;

                    double spinParameter = (spinRate[0] * GamepieceSimConstants.FUEL_RADIUS) / speed;
                    double liftCoefficient = GamepieceSimConstants.MAGNUS_CONSTANT * spinParameter;

                    double dragMagnitude = 0.5
                        * GamepieceSimConstants.AIR_DENSITY
                        * dragCoefficient
                        * GamepieceSimConstants.CROSS_SECTIONAL_AREA
                        * speed
                        * speed;
                    double dragAccelX = -(dragMagnitude / GamepieceSimConstants.FUEL_MASS) * (velocity[0] / speed);
                    double dragAccelY = -(dragMagnitude / GamepieceSimConstants.FUEL_MASS) * (velocity[1] / speed);
                    double dragAccelZ = -(dragMagnitude / GamepieceSimConstants.FUEL_MASS) * (velocity[2] / speed);

                    double xySpeed = Math.sqrt(velocity[0] * velocity[0] + velocity[1] * velocity[1]);
                    double liftMagnitude = 0.5
                        * GamepieceSimConstants.AIR_DENSITY
                        * liftCoefficient
                        * GamepieceSimConstants.CROSS_SECTIONAL_AREA
                        * xySpeed
                        * xySpeed;
                    double liftAccelZ = liftMagnitude / GamepieceSimConstants.FUEL_MASS;

                    double spinDecayRate = GamepieceSimConstants.SPIN_DECAY_COEFFICIENT * spinRate[0] * spinRate[0];

                    velocity[0] += dragAccelX * SubsystemConstants.SIM_UPDATE_PERIOD;
                    velocity[1] += dragAccelY * SubsystemConstants.SIM_UPDATE_PERIOD;
                    velocity[2] += (dragAccelZ + liftAccelZ - GamepieceSimConstants.GRAVITY)
                        * SubsystemConstants.SIM_UPDATE_PERIOD;

                    spinRate[0] -= spinDecayRate * SubsystemConstants.SIM_UPDATE_PERIOD;
                    spinRate[0] = Math.max(0, spinRate[0]);

                    position[0] += velocity[0] * SubsystemConstants.SIM_UPDATE_PERIOD;
                    position[1] += velocity[1] * SubsystemConstants.SIM_UPDATE_PERIOD;
                    position[2] += velocity[2] * SubsystemConstants.SIM_UPDATE_PERIOD;

                    double blueHubX = GamepieceSimConstants.HUB_DISTANCE_FROM_WALL;
                    double blueHubY = FieldConstants.FIELD_WIDTH / 2.0;
                    double redHubX = FieldConstants.FIELD_LENGTH - GamepieceSimConstants.HUB_DISTANCE_FROM_WALL;
                    double redHubY = blueHubY;

                    checkHubCollision(position, velocity, blueHubX, blueHubY, GamepieceSimConstants.FUEL_RADIUS);
                    checkHubCollision(position, velocity, redHubX, redHubY, GamepieceSimConstants.FUEL_RADIUS);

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
    double halfSize = GamepieceSimConstants.HUB_SIZE / 2.0;
    double halfOpening = GamepieceSimConstants.HUB_OPENING_SIZE / 2.0;

    if (position[2] >= GamepieceSimConstants.HUB_OPENING_HEIGHT - fuelRadius
        && position[2] <= GamepieceSimConstants.HUB_OPENING_HEIGHT + fuelRadius) {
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
          velocity[0] = -velocity[0] * GamepieceSimConstants.RESTITUTION_COEFFICIENT;
          position[0] = hubX + Math.signum(dx) * (halfSize + fuelRadius);
        } else {
          velocity[1] = -velocity[1] * GamepieceSimConstants.RESTITUTION_COEFFICIENT;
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

      if (shouldIntakeFuel(fuelPose, robotPose)) {
        toRemove.add(id);
        Commands.waitSeconds(0.8).andThen(shoot()).schedule();
      } else {
        updateFuelPhysics(id, fuelPose, fuelVel);

        fuelPose = RobotState.getFuelPoses().get(id);
        fuelVel = fuelVelocities.getOrDefault(id, new Translation3d());
        handleRobotCollision(id, fuelPose, fuelVel, robotPose, robotVel);
      }

      fuelPose = RobotState.getFuelPoses().get(id);
      fuelVel = fuelVelocities.getOrDefault(id, new Translation3d());
      handleFieldBoundaries(id, fuelPose, fuelVel);
    }

    for (int id : toRemove) {
      RobotState.getFuelPoses().remove(id);
      fuelVelocities.remove(id);
      collidingFuel.remove(id);
    }
  }

  private static void updateFuelPhysics(int id, Pose3d fuelPose, Translation3d fuelVel) {
    double newVz = fuelVel.getZ() - GamepieceSimConstants.GRAVITY * SubsystemConstants.SIM_UPDATE_PERIOD;

    double speed = Math.sqrt(fuelVel.getX() * fuelVel.getX() + fuelVel.getY() * fuelVel.getY() + newVz * newVz);
    double dragFactor = 1.0;
    if (speed > 0.01) {
      double reynoldsNumber = (speed * GamepieceSimConstants.FUEL_DIAMETER) / GamepieceSimConstants.KINEMATIC_VISCOSITY;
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

      double dragMagnitude = 0.5 * GamepieceSimConstants.AIR_DENSITY * dragCoefficient *
          GamepieceSimConstants.CROSS_SECTIONAL_AREA * speed * speed;
      double dragAccel = dragMagnitude / GamepieceSimConstants.FUEL_MASS;
      dragFactor = Math.max(0, 1.0 - (dragAccel / speed) * SubsystemConstants.SIM_UPDATE_PERIOD);
    }

    double newVx = fuelVel.getX() * dragFactor;
    double newVy = fuelVel.getY() * dragFactor;
    newVz *= dragFactor;

    double newX = fuelPose.getX() + newVx * SubsystemConstants.SIM_UPDATE_PERIOD;
    double newY = fuelPose.getY() + newVy * SubsystemConstants.SIM_UPDATE_PERIOD;
    double newZ = fuelPose.getZ() + newVz * SubsystemConstants.SIM_UPDATE_PERIOD;

    if (newZ <= GamepieceSimConstants.FUEL_RADIUS) {
      newZ = GamepieceSimConstants.FUEL_RADIUS;
      if (newVz < 0) {
        newVz = -newVz * FieldConstants.FIELD_COR;
        newVx *= 0.98;
        newVy *= 0.98;
      }
    }

    fuelVelocities.put(id, new Translation3d(newVx, newVy, newVz));
    RobotState.getFuelPoses().put(id, new Pose3d(newX, newY, newZ, fuelPose.getRotation()));
  }

  private static void handleRobotCollision(
      int id,
      Pose3d fuelPose,
      Translation3d fuelVel,
      Pose2d robotPose,
      Translation2d robotVel) {
    if (fuelPose.getZ() > PhysicalConstants.BUMPER_HEIGHT) {
      collidingFuel.remove(id);
      return;
    }

    Translation2d fuelLocalPos = fuelPose.getTranslation().toTranslation2d()
        .minus(robotPose.getTranslation())
        .rotateBy(robotPose.getRotation().unaryMinus());

    double halfL = PhysicalConstants.ROBOT_LENGTH / 2.0;
    double halfW = PhysicalConstants.ROBOT_WIDTH / 2.0;
    double r = GamepieceSimConstants.FUEL_RADIUS;

    double closestX = Math.max(-halfL, Math.min(fuelLocalPos.getX(), halfL));
    double closestY = Math.max(-halfW, Math.min(fuelLocalPos.getY(), halfW));

    double dx = fuelLocalPos.getX() - closestX;
    double dy = fuelLocalPos.getY() - closestY;
    double distanceSquared = dx * dx + dy * dy;

    if (distanceSquared < r * r) {
      double distance = Math.sqrt(distanceSquared);

      if (distance < 0.0001) {
        double absX = Math.abs(fuelLocalPos.getX());
        double absY = Math.abs(fuelLocalPos.getY());
        Translation2d pushDirection;
        if (absX > absY) {
          pushDirection = new Translation2d(Math.signum(fuelLocalPos.getX()), 0);
        } else {
          pushDirection = new Translation2d(0, Math.signum(fuelLocalPos.getY()));
        }
        Translation2d worldPush = pushDirection.rotateBy(robotPose.getRotation());
        Translation3d newPos = new Translation3d(
            robotPose.getX() + worldPush.getX() * (halfL + r),
            robotPose.getY() + worldPush.getY() * (halfW + r),
            Math.max(GamepieceSimConstants.FUEL_RADIUS, fuelPose.getZ()));
        RobotState.getFuelPoses().put(id, new Pose3d(newPos, fuelPose.getRotation()));
        collidingFuel.remove(id);
        return;
      }

      if (!collidingFuel.contains(id)) {
        collidingFuel.add(id);

        Translation2d localNormal = new Translation2d(dx / distance, dy / distance);
        Translation2d worldNormal = localNormal.rotateBy(robotPose.getRotation());

        double overlap = r - distance;
        double pushDistance = overlap + 0.001;
        Translation2d correction = worldNormal.times(pushDistance);

        double correctedZ = Math.max(GamepieceSimConstants.FUEL_RADIUS, fuelPose.getZ());
        Translation3d newPos = new Translation3d(
            fuelPose.getX() + correction.getX(),
            fuelPose.getY() + correction.getY(),
            correctedZ);

        Translation2d fuelVel2d = fuelVel.toTranslation2d();
        Translation2d relativeVel = fuelVel2d.minus(robotVel);
        double velocityAlongNormal = relativeVel.dot(worldNormal);

        double bounce = velocityAlongNormal * (1.0 + PhysicalConstants.ROBOT_COR);
        Translation2d reflectedVel = relativeVel.minus(worldNormal.times(bounce));
        Translation2d newVel2d = reflectedVel.plus(robotVel);

        double newVz = fuelVel.getZ();
        if (fuelPose.getZ() <= PhysicalConstants.BUMPER_HEIGHT && fuelVel.getZ() < 0) {
          newVz = -fuelVel.getZ() * PhysicalConstants.ROBOT_COR;
        }

        fuelVelocities.put(id, new Translation3d(newVel2d.getX(), newVel2d.getY(), newVz));
        RobotState.getFuelPoses().put(id, new Pose3d(newPos, fuelPose.getRotation()));
      }
    } else {
      collidingFuel.remove(id);
    }
  }

  private static void handleFieldBoundaries(int id, Pose3d fuelPose, Translation3d fuelVel) {
    Translation3d pos = fuelPose.getTranslation();
    Translation3d vel = fuelVel;
    boolean updated = false;

    if (pos.getX() < GamepieceSimConstants.FUEL_RADIUS && vel.getX() < 0) {
      pos = pos.plus(new Translation3d(GamepieceSimConstants.FUEL_RADIUS - pos.getX(), 0, 0));
      vel = vel.plus(new Translation3d(-(1 + FieldConstants.FIELD_COR) * vel.getX(), 0, 0));
      updated = true;
    } else if (pos.getX() > FieldConstants.FIELD_LENGTH - GamepieceSimConstants.FUEL_RADIUS && vel.getX() > 0) {
      pos = pos.plus(
          new Translation3d(FieldConstants.FIELD_LENGTH - GamepieceSimConstants.FUEL_RADIUS - pos.getX(), 0, 0));
      vel = vel.plus(new Translation3d(-(1 + FieldConstants.FIELD_COR) * vel.getX(), 0, 0));
      updated = true;
    }

    if (pos.getY() < GamepieceSimConstants.FUEL_RADIUS && vel.getY() < 0) {
      pos = pos.plus(new Translation3d(0, GamepieceSimConstants.FUEL_RADIUS - pos.getY(), 0));
      vel = vel.plus(new Translation3d(0, -(1 + FieldConstants.FIELD_COR) * vel.getY(), 0));
      updated = true;
    } else if (pos.getY() > FieldConstants.FIELD_WIDTH - GamepieceSimConstants.FUEL_RADIUS && vel.getY() > 0) {
      pos = pos.plus(
          new Translation3d(0, FieldConstants.FIELD_WIDTH - GamepieceSimConstants.FUEL_RADIUS - pos.getY(), 0));
      vel = vel.plus(new Translation3d(0, -(1 + FieldConstants.FIELD_COR) * vel.getY(), 0));
      updated = true;
    }

    if (updated) {
      RobotState.getFuelPoses().put(id, new Pose3d(pos, fuelPose.getRotation()));
      fuelVelocities.put(id, vel);
    }
  }

  private static boolean shouldIntakeFuel(Pose3d fuelPose, Pose2d robotPose) {
    if (fuelPose.getZ() > PhysicalConstants.INTAKE_HEIGHT)
      return false;

    Translation2d relativePos = new Pose2d(fuelPose.getTranslation().toTranslation2d(), Rotation2d.kZero)
        .relativeTo(robotPose)
        .getTranslation();

    double halfLength = PhysicalConstants.ROBOT_LENGTH / 2.0;
    double halfWidth = PhysicalConstants.ROBOT_WIDTH / 2.0;
    double intakeDepth = PhysicalConstants.BUMPER_THICKNESS + PhysicalConstants.INTAKE_DISTANCE_FROM_BUMPER;

    double intakeYMin = -halfWidth * 0.8;
    double intakeYMax = halfWidth * 0.8;

    boolean inIntakeYRange = relativePos.getY() >= intakeYMin && relativePos.getY() <= intakeYMax;

    boolean inLeftIntake = inIntakeYRange &&
        relativePos.getX() >= halfLength &&
        relativePos.getX() <= halfLength + intakeDepth;

    boolean inRightIntake = inIntakeYRange &&
        relativePos.getX() <= -halfLength &&
        relativePos.getX() >= -(halfLength + intakeDepth);

    return inLeftIntake || inRightIntake;
  }

  public static void spawnStartingFuel() {
    RobotState.getFuelPoses().clear();
    fuelVelocities.clear();
    collidingFuel.clear();

    Translation3d center = new Translation3d(FieldConstants.FIELD_LENGTH / 2,
        FieldConstants.FIELD_WIDTH / 2, GamepieceSimConstants.FUEL_RADIUS);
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
        spawnFuel(new Translation3d(0.076 + 0.152 * j, 5.95 + 0.076 + 0.152 * i, GamepieceSimConstants.FUEL_RADIUS));
        spawnFuel(new Translation3d(0.076 + 0.152 * j, 5.95 - 0.076 - 0.152 * i, GamepieceSimConstants.FUEL_RADIUS));
        spawnFuel(new Translation3d(FieldConstants.FIELD_LENGTH - 0.076 - 0.152 * j, 2.09 + 0.076 + 0.152 * i,
            GamepieceSimConstants.FUEL_RADIUS));
        spawnFuel(new Translation3d(FieldConstants.FIELD_LENGTH - 0.076 - 0.152 * j, 2.09 - 0.076 - 0.152 * i,
            GamepieceSimConstants.FUEL_RADIUS));
      }
    }
  }

  private static void spawnFuel(Translation3d position) {
    int id = NEXT_FUEL_ID.getAndIncrement();
    RobotState.getFuelPoses().put(id, new Pose3d(position, new Rotation3d()));
    fuelVelocities.put(id, new Translation3d());
  }
}
