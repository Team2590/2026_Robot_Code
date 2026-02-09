package frc.robot.util;

import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.MathUtil;

public class ShootWhileMove {

  public static double hub_x = 0;
  public static double hub_y = 0;
  //ensure that units are the same for turret_x and robotPose
  public static double turret_x = 0;
  //ensure that units are the same for turret_y and robotPose
  public static double turret_y = 0;
  public static double offset_x = 0;
  public static double offset_y = 0;

  public static class ShootWhileMoveOutputs {
    public double flywheelRPM = 0.0;
    public double turretPositionDegrees = 0;
    public double hoodPositionDegrees = 0.0;
  }

  public static ShootWhileMoveOutputs updateOutputs(Pose2d robotPose) {
    return turretPositionToHub(robotPose);
  }
    
  public static ShootWhileMoveOutputs turretPositionToHub(Pose2d robotPose){
    double theta = robotPose.getRotation().getRadians();
    double rotated_offset_x = (offset_x*Math.cos(theta)) - (offset_y*Math.sin(theta));
    double rotated_offset_y = (offset_x*Math.sin(theta)) + (offset_y*Math.cos(theta));
    double field_offset_x = robotPose.getX() + rotated_offset_x;
    double field_offset_y = robotPose.getY() + rotated_offset_y;
    double distance_x = hub_x - field_offset_x;
    double distance_y = hub_y - field_offset_y;
    double robotAngle = robotPose.getRotation().getDegrees();
    double distance_hub = Math.sqrt((distance_x*distance_x)+(distance_y*distance_y));
    double hubAngle = Math.toDegrees(Math.atan2(distance_y,distance_x));
    double turretAngle = hubAngle - robotAngle;
    double turretPositionDegrees = MathUtil.inputModulus(turretAngle,-180,180);
  

    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();
    outputs.turretPositionDegrees = turretPositionDegrees;
    outputs.flywheelRPM = 0;
    outputs.hoodPositionDegrees = 0;

    return outputs;

    




    


  }
}
