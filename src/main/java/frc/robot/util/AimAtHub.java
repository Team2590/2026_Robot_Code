package frc.robot.util;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.turret.*;
import frc.robot.FieldConstants;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.subsystems.drive.Drive;

public class AimAtHub extends Command {

  private final Turret turret;
  private final Drive drive;
  private static final double turret_offset = 0.0;

  public AimAtHub(Turret turret, Drive drive) {
    this.turret = turret;
    this.drive = drive;
    addRequirements(turret);
  }

  @Override
  public void execute() {

    double robotX = drive.getPose().getX();
    double robotY = drive.getPose().getY();
    double robotAngle = drive.getPose().getRotation().getRadians();

    double turretX = robotX + Math.cos(robotAngle) * turret_offset;
    double turretY = robotY + Math.sin(robotAngle) * turret_offset;

    double hubX;
    double hubY;

    if (DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
        == DriverStation.Alliance.Blue) {
      hubX = FieldConstants.Blue.HUB_CENTER_X;
      hubY = FieldConstants.Blue.HUB_CENTER_Y;
    } else {
      hubX = FieldConstants.Red.HUB_CENTER_X;
      hubY = FieldConstants.Red.HUB_CENTER_Y;
    }

    double distance_x = hubX - turretX;
    double distance_y = hubY - turretY;

    double hubAngle = Math.atan2(distance_y, distance_x);
    turret.setPositionDegreesFieldRelative(hubAngle);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}