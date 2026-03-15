package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.PhysicalConstants;
import frc.robot.SubsystemConstants;
import frc.robot.RobotState;
import frc.robot.util.RobotZone;
import frc.robot.util.RobotZone.Zones;
import org.littletonrobotics.junction.Logger;

public class HoodDefaultCommand extends Command {
  public HoodDefaultCommand() {
    addRequirements(RobotState.getHood());
  }

  @Override
  public void execute() {
    if (SubsystemConstants.tuningMode) {
      RobotState.getHood().getIO().setPositionDegreesTuning();
    } else {
      ChassisSpeeds chassisSpeeds = RobotState.getDrive().getChassisSpeeds();
      var currentPose = RobotState.getDrive().getPose();
      var predictedPose = RobotZone.predictPose(currentPose, chassisSpeeds, 1.0);
      Zones predictedZone = RobotZone.getZoneAt(predictedPose);
      Logger.recordOutput("Odometry/PredictedZone", predictedZone.toString());
      Logger.recordOutput("Odometry/PredictedPose", predictedPose);

      boolean trenchSoon = RobotZone.willCrossTrenchWithin(currentPose, chassisSpeeds, 1.0);
      Logger.recordOutput("Hood/TrenchOverrideActive", trenchSoon);
      if (trenchSoon) {
          RobotState.getHood().setPositionDegrees(PhysicalConstants.HOOD_MIN);
          return;
      }

      double chassisSpeedMps = Math.hypot(
          chassisSpeeds.vxMetersPerSecond,
          chassisSpeeds.vyMetersPerSecond);
      if (chassisSpeedMps > 0.7 * RobotState.getDrive().getMaxLinearSpeedMetersPerSec()) {
          RobotState.getHood().setPositionDegrees(15.1);
          return;
      }
      RobotState.getHood().setPositionDegrees(
          RobotState.getShootWhileMoveOutputs().hoodPositionDegrees);
    }
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getHood().getIO().stop();
  }
}
