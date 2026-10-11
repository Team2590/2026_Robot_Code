package frc.robot.subsystems.hood;

import org.littletonrobotics.junction.Logger;

import frc.robot.PhysicalConstants;
import frc.robot.RobotState;
import frc.robot.SubsystemConstants;
import frc.robot.subsystems.localization.Localization;
import frc.robot.util.RobotZone;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Hood extends SubsystemBase {
  private final HoodIO io;
  private HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();
  private static final double TRENCH_LOOKAHEAD_SECONDS = 0.5;
  private boolean trenchAhead = false;

  public Hood(HoodIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hood", inputs);
    trenchAhead = computeTrenchAhead();
    Logger.recordOutput("Hood/TrenchAhead", trenchAhead);
  }


  private boolean computeTrenchAhead() {
    Pose2d pose = Localization.getEstimatedPose();
    ChassisSpeeds fieldVelocity = ChassisSpeeds.fromRobotRelativeSpeeds(
        RobotState.getDrive().getChassisSpeeds(), pose.getRotation());
    Translation2d current = pose.getTranslation();
    Translation2d predicted = current.plus(new Translation2d(
        fieldVelocity.vxMetersPerSecond * TRENCH_LOOKAHEAD_SECONDS,
        fieldVelocity.vyMetersPerSecond * TRENCH_LOOKAHEAD_SECONDS));
    for (int i = 0; i <= 20; i++) {
      if (RobotZone.TRENCH_ZONE.contains(current.interpolate(predicted, i / 20.0))) {
        return true;
      }
    }
    return false;
  }

  public boolean isTrenchAhead() {
    return trenchAhead;
  }

  public void setPositionDegrees(double degrees) {
    double limitDegrees = Math.max(PhysicalConstants.HOOD_MIN, Math.min(degrees, PhysicalConstants.HOOD_MAX));
    io.setPositionDegrees(limitDegrees);
  }

  public Command lowerHood() {
    return run(() -> io.setPositionDegrees(PhysicalConstants.HOOD_MIN + 0.1));
  }

  public void setVoltage(double voltage) {
    io.setVoltage(voltage);
  }

  public double getCharacterizationVelocity() {
    return inputs.velocityRotationsPerSec;
  }

  public boolean atTarget() {
    double targetDegrees = inputs.targetDegrees;
    return Math.abs(inputs.positionDegrees - targetDegrees) <= 0.6;
  }

  public HoodIO getIO() {
    return io;
  }

  public double getPositionDegrees() {
    return inputs.positionDegrees;
  }

  public Rotation3d getHoodRotation3d() {
    return new Rotation3d(Units.degreesToRadians(getPositionDegrees()), 0, 0);
  }
}
