package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.RobotState;

public class RobotZone {
    public static enum Zones {
        FEEDING,
        SCORING,
        UNDER_TRENCH
    }

    public RobotZone(){}

    private static double OUTER_RED_TRENCH_MARK = 13;
    private static double INNER_RED_TRENCH_MARK = 10.877;
    private static double INNER_BLUE_TRENCH_MARK = 5.633;
    private static double OUTER_BLUE_TRENCH_MARK = 3.55;

    public static Zones getZone(){
        return getZone(RobotState.getDrive().getPose());
    }

    public static Zones getZone(Pose2d pose){
        double poseXCoord = pose.getX();
        if(DriverStation.getAlliance().isPresent()){
            if(DriverStation.getAlliance().get() == Alliance.Red){
                if(poseXCoord > OUTER_RED_TRENCH_MARK){
                    return Zones.SCORING;
                } else if (poseXCoord > INNER_RED_TRENCH_MARK) {
                    return Zones.UNDER_TRENCH;
                } else if (poseXCoord > INNER_BLUE_TRENCH_MARK){
                    return Zones.FEEDING;
                } else if (poseXCoord > OUTER_BLUE_TRENCH_MARK){
                    return Zones.UNDER_TRENCH;
                } else {
                    return Zones.FEEDING;
                }
            } else {
                if(poseXCoord < OUTER_BLUE_TRENCH_MARK){
                    return Zones.SCORING;
                } else if (poseXCoord < INNER_BLUE_TRENCH_MARK){
                    return Zones.UNDER_TRENCH;
                } else if (poseXCoord < INNER_RED_TRENCH_MARK){
                    return Zones.FEEDING;
                } else if (poseXCoord < OUTER_RED_TRENCH_MARK){
                    return Zones.UNDER_TRENCH;
                } else {
                    return Zones.FEEDING;
                }
            }
        } else {
            return Zones.FEEDING;
        }
    }
}
