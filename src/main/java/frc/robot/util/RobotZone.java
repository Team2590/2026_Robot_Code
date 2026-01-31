package frc.robot.util;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.RobotState;

public class RobotZone {
    public static enum Zones {
        FEEDING,
        SCORING,
        UNDER_TRENCH
    }

    public static Zones ROBOT_ZONE;

    public RobotZone(){
        ROBOT_ZONE = Zones.SCORING;
    }

    public static void periodic(){
        double poseXCoord = RobotState.getDrive().getPose().getX();
        if(DriverStation.getAlliance().isPresent()){
            if(DriverStation.getAlliance().get() == Alliance.Red){
                if(poseXCoord > 13){
                    ROBOT_ZONE = Zones.SCORING;
                } else if (poseXCoord > 10.877) {
                    ROBOT_ZONE = Zones.UNDER_TRENCH;
                } else if (poseXCoord > 5.633){
                    ROBOT_ZONE = Zones.FEEDING;
                } else if (poseXCoord > 3.55){
                    ROBOT_ZONE = Zones.UNDER_TRENCH;
                } else {
                    ROBOT_ZONE = Zones.FEEDING;
                }
            } else {
                if(poseXCoord < 3.55){
                    ROBOT_ZONE = Zones.SCORING;
                } else if (poseXCoord < 5.633){
                    ROBOT_ZONE = Zones.UNDER_TRENCH;
                } else if (poseXCoord < 10.877){
                    ROBOT_ZONE = Zones.FEEDING;
                } else if (poseXCoord < 13){
                    ROBOT_ZONE = Zones.UNDER_TRENCH;
                } else {
                    ROBOT_ZONE = Zones.FEEDING;
                }
            }
        }
    }

    public static Zones getZone(){
        return ROBOT_ZONE;
    }
}
