package frc.robot.util;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.turret.*;
import frc.robot.FieldConstants.Blue;

public class AimAtHub extends Command {

  private final Turret turret;

  public AimAtHub(Turret turret) {
    this.turret = turret;
    addRequirements(turret);
  }

  @Override
  public void execute() {
    double distance_x = Blue.HUB_CENTER_X;
    double distance_y = Blue.HUB_CENTER_Y;
    double hubAngle = Math.atan2(distance_x, distance_y);
    turret.setPositionDegreesFieldRelative(hubAngle);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}