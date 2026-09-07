package frc.robot.subsystems.turret;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.turret.TurretIO.TurretIOInputs;
import frc.robot.util.TurretUtil;

public class Turret extends SubsystemBase {
  public TurretIO turretIO;
  private TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();

  public Turret(TurretIO turretIO) {
    this.turretIO = turretIO;
  }

  @Override
  public void periodic() {
    turretIO.updateInputs(inputs);
    Logger.processInputs("Turret", inputs);
  }

  public void setPositionDegreesFieldRelative(double positionDegrees, double velocityDegreesPerSec) {
    double currentDeg = getPositionDegreesRobotRelative();
    double targetDeg = TurretUtil.getSafeTurretAngleDeg(positionDegrees, currentDeg);
    double errorDegrees = targetDeg - currentDeg;
    turretIO.setPositionDegrees(
        targetDeg,
        TurretUtil.clampVelocityFeedforward(currentDeg, velocityDegreesPerSec, errorDegrees));
  }

  public double getPositionDegreesRobotRelative() {
    return inputs.positionDegrees;
  }

  public Rotation3d getTurretRotation3d() {
    return new Rotation3d(0, 0, Units.degreesToRadians(getPositionDegreesRobotRelative()));
  }

  public boolean atTarget() {
    return Math.abs(inputs.positionDegrees - inputs.targetDegrees) <= 8;
  }

  public boolean isFarFromTarget(){
    return Math.abs(inputs.positionDegrees - inputs.targetDegrees) > 50;
  }

  public void setVoltage(double voltage) {
    turretIO.setVoltage(voltage);
  }

  public double getCharacterizationVelocity() {
    return inputs.velocityRotationsPerSec;
  }

  public TurretIO getIO() {
    return turretIO;
  }

  public double getSupplyCurrentAmps() {
    return inputs.supplyCurrentAmps;
  }
}
