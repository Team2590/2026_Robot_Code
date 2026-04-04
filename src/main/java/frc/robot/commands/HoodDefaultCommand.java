package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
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
    var hood = RobotState.getHood();
    if (hood == null) {
      return;
    }

    if (SubsystemConstants.tuningMode) {
      hood.getIO().setPositionDegreesTuning();
    } else {
      var drive = RobotState.getDrive();
      var shootWhileMove = RobotState.getShootWhileMoveOutputs();
      if (drive == null || shootWhileMove == null) {
        hood.getIO().stop();
        return;
      }

      ChassisSpeeds chassisSpeeds = drive.getChassisSpeeds();
      var currentPose = drive.getPose();
      boolean trenchSoon = UnderTrenchUtil.trenchOverrideActive(currentPose, chassisSpeeds);
      if (trenchSoon) {
          hood.setPositionDegrees(PhysicalConstants.HOOD_MIN + 0.1);
          return;
      }

      // double chassisSpeedMps = Math.hypot(
      //     chassisSpeeds.vxMetersPerSecond,
      //     chassisSpeeds.vyMetersPerSecond);
      // if (chassisSpeedMps > 0.7 * drive.getMaxLinearSpeedMetersPerSec()) {
      //     hood.setPositionDegrees(15.1);
      //     return;
      // }
      hood.setPositionDegrees(shootWhileMove.hoodPositionDegrees);
    }
  }

  @Override
  public void end(boolean interrupted) {
    RobotState.getHood().getIO().stop();
  }
}
