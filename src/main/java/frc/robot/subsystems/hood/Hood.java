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
  private static final double TRENCH_LOOKAHEAD_SECONDS = 0.25;
  private boolean trenchAhead = false;

  public Hood(HoodIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hood", inputs);
    trenchAhead = isTrenchAhead();
    Logger.recordOutput("Hood/TrenchAhead", trenchAhead);
  }


  private boolean isTrenchAhead() {
    Pose2d pose = Localization.getEstimatedPose();
    ChassisSpeeds fieldVelocity = ChassisSpeeds.fromRobotRelativeSpeeds(
        RobotState.getDrive().getChassisSpeeds(), pose.getRotation());
    Translation2d current = pose.getTranslation();
    Translation2d predicted = current.plus(new Translation2d(
        fieldVelocity.vxMetersPerSecond * TRENCH_LOOKAHEAD_SECONDS,
        fieldVelocity.vyMetersPerSecond * TRENCH_LOOKAHEAD_SECONDS));
    for (double t = 0.0; t <= 1.0; t += 0.1) {
      if (RobotZone.TRENCH_ZONE.contains(current.interpolate(predicted, t))) {
        return true;
      }
    }
    return false;
  }

  public void setPositionDegrees(double degrees) {
    if (trenchAhead) {
      degrees = PhysicalConstants.HOOD_MIN + 0.1;
    }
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
