package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.PhysicalConstants;
import frc.robot.SubsystemConstants;
import frc.robot.PhysicalConstants;
import frc.robot.RobotState;
import frc.robot.util.UnderTrenchUtil;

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
      boolean trenchSoon = UnderTrenchUtil.trenchOverrideActive(currentPose, chassisSpeeds);
      if (trenchSoon) {
          RobotState.getHood().setPositionDegrees(PhysicalConstants.HOOD_MIN + 0.1);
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
