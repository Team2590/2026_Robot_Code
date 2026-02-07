package frc.robot.util;

import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.math.geometry.Pose2d;

public class ShootWhileMove {

  public static double hub_x = 0;
  public static double hub_y = 0;

  public static class ShootWhileMoveOutputs {
    public double flywheelRPM = 0.0;
    public double turretPositionDegrees = 0;
    public double hoodPositionDegrees = 0.0;
  }

  public static ShootWhileMoveOutputs updateOutputs(Pose2d robotPose) {
    ShootWhileMoveOutputs outputs = new ShootWhileMoveOutputs();
    outputs.turretPositionDegrees = turretPositionToHub(robotPose);
        return outputs;
      }
    
      public static double turretPositionToHub(Pose2d robotPose){
    double distance_x = hub_x - robotPose.getX();
    double distance_y = hub_y - robotPose.getY();
    double distance_hub = Math.sqrt((distance_x*distance_x)+(distance_y*distance_y));
    double robotAngleToHub = Math.toDegrees(Math.atan2(distance_y,distance_x));
    return robotAngleToHub;


  }
}
